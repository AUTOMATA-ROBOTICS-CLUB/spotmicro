"""Build docs/commentary.html, the commentary on the firmware, from docs/src.

The page pairs the firmware's source (read from firmware/ at build time, so the listing is always
the real code) with a commentary written in docs/src/commentary.md. That file is plain text with a
few marks:

    # id | Title            a chapter (numbered in order; "#* id | Title" for an unnumbered one)
    ## id | Title           a section in it
    [[gait.h 57-61]]        lines in a firmware file, shown on the right when clicked
    [[57-61]] or [[57]]     the same file as the reference before it in the section
    [[gait.h 57, 79-81]]    several places at once
    {{swing}}               a link to the section whose id is "swing" (shown as its number)
    {{INCLUDES}}            the table of which program uses which header (made here)
    `code`  **bold**  *italic*
    - item                  a list
        indented            a block of maths or code, kept as written
    <<< ... >>>             raw HTML, passed through

Every line reference is checked against the file: a reference past the end stops the build. The
files' contents are pinned in src/commentary_pins.json; when one changes, the build lists the
references into it so they can be checked, and the page says which files changed. After checking,
`python docs/build_commentary.py --pin` records the files as they are now.

    python docs/build_commentary.py          # or python docs/build.py, which builds both pages
"""

import hashlib
import html
import json
import re
import subprocess
import sys
from pathlib import Path

DOCS = Path(__file__).resolve().parent
ROOT = DOCS.parent
SRC = DOCS / "src"
FIRMWARE = ROOT / "firmware"
PINS = SRC / "commentary_pins.json"

# The firmware files, in the order the listing offers them.
FILES = [
    "platformio.ini",
    "include/robot_config.h",
    "include/servo_cal.h",
    "include/leg_kinematics.h",
    "include/body_kinematics.h",
    "include/gait.h",
    "include/imu.h",
    "src/robot.cpp",
    "src/wifi.h",
    "src/robot_page.h",
    "src/pc_controller.cpp",
    "src/i2c_scan.cpp",
    "src/servo_tool.cpp",
    "src/calibrate.cpp",
    "src/calibrate_keys.h",
    "src/leg_ik.cpp",
]
# The programs: each is built from one .cpp and the headers it includes.
PROGRAMS = [
    "src/i2c_scan.cpp",
    "src/servo_tool.cpp",
    "src/calibrate.cpp",
    "src/leg_ik.cpp",
    "src/robot.cpp",
]
# Not C++ worth indexing: the web page is HTML and JavaScript in a string.
NOT_INDEXED = {"platformio.ini", "src/robot_page.h"}


def short(path):
    return path.rsplit("/", 1)[-1]


def read_sources():
    sources = {}
    for path in FILES:
        text = (FIRMWARE / path).read_text()
        # The WiFi password is in the repository, but needn't be on every copy of this page.
        text = re.sub(r'(AP_PASS = )"[^"]*"', r'\1"********"', text)
        sources[path] = text
    return sources


# ---- Includes ----------------------------------------------------------------------------------


def direct_includes(sources):
    by_short = {short(p): p for p in FILES}
    includes = {}
    for path, text in sources.items():
        names = re.findall(r'^#include "([^"]+)"', text, re.MULTILINE)
        includes[path] = [by_short[n] for n in names if n in by_short]
    return includes


def closure(path, includes, seen=None):
    """`path` and every firmware file it includes, directly or through another."""
    seen = set() if seen is None else seen
    if path not in seen:
        seen.add(path)
        for included in includes.get(path, []):
            closure(included, includes, seen)
    return seen


def includes_table(includes):
    headers = [p for p in FILES if p.endswith(".h")]
    rows = []
    for program in PROGRAMS:
        reach = closure(program, includes)
        cells = []
        for header in headers:
            if header in includes[program]:
                cells.append('<td class="inc direct" title="included directly">●</td>')
            elif header in reach:
                cells.append('<td class="inc via" title="through another header">○</td>')
            else:
                cells.append("<td></td>")
        rows.append(f"<tr><th>{short(program)}</th>{''.join(cells)}</tr>")
    head = "".join(f"<th><span>{short(h)}</span></th>" for h in headers)
    return (
        '<div class="tbl-wrap"><table class="incl"><thead><tr><th>program</th>'
        f"{head}</tr></thead><tbody>{''.join(rows)}</tbody></table></div>"
        '<p class="caption">● included directly, ○ through another header. '
        "pc_controller.cpp runs on a PC and includes none of them.</p>"
    )


# ---- Index of names ----------------------------------------------------------------------------

KEYWORDS = {
    "return",
    "else",
    "if",
    "while",
    "for",
    "switch",
    "case",
    "new",
    "delete",
    "throw",
    "using",
    "typedef",
    "sizeof",
    "do",
    "goto",
    "function",
}
FUNCTION = re.compile(r"^(?:template\s*<[^>]*>\s*)?((?:[A-Za-z_][\w:<>,]*[\s*&]+)+)([A-Za-z_]\w*)\(")
CONSTANT = re.compile(
    r"^\s*(?:static\s+)?(?:constexpr|const)\s+[\w:<>\s*]+?\b([A-Z][A-Z0-9_]+)\b\s*(?:\[[^\]]*\])?\s*="
)
DEFINE = re.compile(r"^#define\s+([A-Z][A-Z0-9_]+)\b")
CALLED_FROM_OUTSIDE = {
    "setup": "called once by the Arduino core",
    "loop": "called over and over by the Arduino core",
    "main": "called when the program starts",
}


def code_only(line):
    """The line without its // comment and string contents, for finding where names are used."""
    line = re.sub(r'"(?:\\.|[^"\\])*"', '""', line)
    return line.split("//", 1)[0]


def find_definitions(sources):
    """[(name, kind, path, line)] for the functions and constants the firmware defines. Only
    top-level functions: a method's name (write, update) is too often some other object's too."""
    found = []
    for path, text in sources.items():
        if path in NOT_INDEXED:
            continue
        lines = text.split("\n")
        for i, line in enumerate(lines):
            if line.lstrip().startswith("//"):
                continue
            match = FUNCTION.match(line)
            if match and match.group(1).split()[0] not in KEYWORDS:
                # A definition has its body's { before any ; (a declaration or a call has a ;).
                rest = "\n".join(code_only(l) for l in lines[i : i + 6])
                brace, semi = rest.find("{"), rest.find(";")
                if brace >= 0 and (semi < 0 or brace < semi):
                    found.append((match.group(2), "function", path, i + 1))
                continue
            match = CONSTANT.match(line) or DEFINE.match(line)
            if match and not line.startswith("#ifndef"):
                found.append((match.group(1), "constant", path, i + 1))
    # A #define inside #ifndef is a default for a -D flag: keep the first one only.
    unique, seen = [], set()
    for item in found:
        if (item[0], item[2]) not in seen:
            seen.add((item[0], item[2]))
            unique.append(item)
    return unique


def find_uses(sources, includes, definitions):
    """For each definition, the lines that use it: in files that are built together with it,
    where it is the only definition of that name."""
    programs = [closure(p, includes) for p in PROGRAMS] + [{"src/pc_controller.cpp"}]
    code = {path: [code_only(l) for l in text.split("\n")] for path, text in sources.items()}
    uses = {}
    for name, _, def_path, def_line in definitions:
        others = [d[2] for d in definitions if d[0] == name and d[2] != def_path]
        pattern = re.compile(rf"\b{re.escape(name)}\b")
        places = []
        for path in FILES:
            if path in NOT_INDEXED:
                continue
            together = [
                g for g in programs if path in g and def_path in g and not any(o in g for o in others)
            ]
            if not together:
                continue
            for i, line in enumerate(code[path]):
                if pattern.search(line) and not (path == def_path and i + 1 == def_line):
                    places.append((path, i + 1))
        uses[(name, def_path)] = places
    return uses


def index_html(sources, includes):
    definitions = find_definitions(sources)
    uses = find_uses(sources, includes, definitions)
    parts = []
    for kind, title in (("function", "Functions"), ("constant", "Constants")):
        items = sorted(
            (d for d in definitions if d[1] == kind),
            key=lambda d: (d[0].lower(), FILES.index(d[2])),
        )
        rows = []
        for name, _, path, line in items:
            where = ref_html(path, [(line, line)], with_file=True)
            used = uses[(name, path)]
            by_file = {}
            for use_path, use_line in used:
                by_file.setdefault(use_path, []).append((use_line, use_line))
            used_html = "; ".join(ref_html(p, ranges, with_file=True) for p, ranges in by_file.items())
            if not used_html:
                used_html = f'<span class="dim">{CALLED_FROM_OUTSIDE.get(name, "not used")}</span>'
            rows.append(f"<tr><td><code>{name}</code></td><td>{where}</td><td>{used_html}</td></tr>")
        parts.append(
            f'<h3>{title}</h3><div class="tbl-wrap"><table class="xref"><thead><tr><th>name</th>'
            f"<th>defined</th><th>used</th></tr></thead><tbody>{''.join(rows)}</tbody></table></div>"
        )
    return "".join(parts), len(definitions)


# ---- The commentary text -----------------------------------------------------------------------


def ref_html(path, ranges, with_file):
    """Links to line ranges in one file: "gait.h 57–61, 79"."""
    links = []
    for first, last in ranges:
        label = str(first) if first == last else f"{first}–{last}"
        links.append(f'<a class="ref" href="#" data-f="{path}" data-a="{first}" data-b="{last}">{label}</a>')
    joined = ", ".join(links)
    return (
        f'<span class="refs"><span class="rf">{short(path)}</span> {joined}</span>' if with_file else joined
    )


class Commentary:
    def __init__(self, sources, includes):
        self.sources = sources
        self.includes = includes
        self.line_counts = {p: t.count("\n") + (0 if t.endswith("\n") else 1) for p, t in sources.items()}
        self.by_short = {short(p): p for p in FILES}
        self.refs = []  # (path, first, last, section id), for checking and for the pins report
        self.errors = []
        self.sections = {}  # id -> number
        self.current_file = None
        self.current_section = None

    def resolve_ref(self, body):
        match = re.match(r"^([\w.]+\.(?:h|cpp|ini))\s+(.*)$", body.strip())
        if match:
            name, numbers = match.groups()
            if name not in self.by_short:
                self.errors.append(f"unknown file in [[{body}]]")
                return body
            self.current_file = self.by_short[name]
            with_file = True
        else:
            numbers, with_file = body, False
            if self.current_file is None:
                self.errors.append(f"[[{body}]] has no file before it in section {self.current_section}")
                return body
        ranges = []
        for part in numbers.split(","):
            bounds = [int(n) for n in re.findall(r"\d+", part)]
            if not 1 <= len(bounds) <= 2:
                self.errors.append(f"can't read [[{body}]]")
                return body
            first, last = bounds[0], bounds[-1]
            if not 1 <= first <= last <= self.line_counts[self.current_file]:
                self.errors.append(
                    f"[[{body}]] in section {self.current_section}: {self.current_file} has "
                    f"{self.line_counts[self.current_file]} lines"
                )
            ranges.append((first, last))
            self.refs.append((self.current_file, first, last, self.current_section))
        return ref_html(self.current_file, ranges, with_file)

    def inline(self, text):
        text = html.escape(text, quote=False)
        code_spans = []

        def keep_code(match):
            code_spans.append(f"<code>{match.group(1)}</code>")
            return f"\0{len(code_spans) - 1}\0"

        text = re.sub(r"`([^`]+)`", keep_code, text)
        text = re.sub(r"\[\[([^\]]+)\]\]", lambda m: self.resolve_ref(m.group(1)), text)
        text = re.sub(
            r"\{\{([\w-]+)\}\}",
            lambda m: f'<a class="sec-ref" href="#{m.group(1)}">§{{{{{m.group(1)}}}}}</a>',
            text,
        )
        text = re.sub(r"\*\*([^*]+)\*\*", r"<strong>\1</strong>", text)
        text = re.sub(r"(?<![\w*])\*([^*\s][^*]*)\*(?![\w*])", r"<em>\1</em>", text)
        return re.sub(r"\0(\d+)\0", lambda m: code_spans[int(m.group(1))], text)

    def render(self, text):
        out, toc = [], []
        chapter_no, section_no = 0, 0
        chapter_open = section_open = False
        paragraph, items, block = [], [], []
        raw = None

        def flush():
            nonlocal paragraph, items, block
            if paragraph:
                out.append(f"<p>{self.inline(' '.join(paragraph))}</p>")
            if items:
                out.append("<ul>" + "".join(f"<li>{self.inline(i)}</li>" for i in items) + "</ul>")
            if block:
                lines = [html.escape(l[4:]) for l in block]
                out.append(f'<pre class="math">{chr(10).join(lines)}</pre>')
            paragraph, items, block = [], [], []

        for line in text.split("\n"):
            if raw is not None:
                if line.strip() == ">>>":
                    out.append("\n".join(raw))
                    raw = None
                else:
                    raw.append(line)
                continue
            if line.strip() == "<<<":
                flush()
                raw = []
                continue
            heading = re.match(r"^(#\*?|##) ([\w-]+) \| (.+)$", line)
            if heading:
                flush()
                mark, ident, title = heading.groups()
                if ident in self.sections or ident in ("top", "contents", "index"):
                    self.errors.append(f"two sections are called {ident}")
                if section_open:
                    out.append("</section>")
                    section_open = False
                if mark.startswith("#") and mark != "##":
                    if chapter_open:
                        out.append("</div>")
                    numbered = mark == "#"
                    if numbered:
                        chapter_no += 1
                        section_no = 0
                    label = f"Chapter {chapter_no}" if numbered else ""
                    self.sections[ident] = str(chapter_no) if numbered else title
                    out.append(
                        f'<div class="chap" id="{ident}"><h2>'
                        + (f'<span class="chap-no">{label}</span>' if label else "")
                        + f"{html.escape(title)}</h2>"
                    )
                    toc.append(("chapter", ident, label, title))
                    chapter_open = True
                    self.current_section = ident
                else:
                    section_no += 1
                    number = f"{chapter_no}.{section_no}" if chapter_no else str(section_no)
                    self.sections[ident] = number
                    out.append(
                        f'<section class="sec" id="{ident}" data-no="{number}" data-title="{html.escape(title)}">'
                        f'<h3><span class="sec-no">{number}</span>{html.escape(title)}</h3>'
                    )
                    toc.append(("section", ident, number, title))
                    section_open = True
                    self.current_section = ident
                self.current_file = None
                continue
            if line.strip() == "{{INCLUDES}}":
                flush()
                out.append(includes_table(self.includes))
                continue
            if line.startswith("    ") and not paragraph and not items:
                block.append(line)
                continue
            if line.startswith("- "):
                if paragraph or block:
                    flush()
                items.append(line[2:])
                continue
            if line.startswith("  ") and items:
                items[-1] += " " + line.strip()
                continue
            if not line.strip():
                flush()
                continue
            if items or block:
                flush()
            paragraph.append(line.strip())
        flush()
        if section_open:
            out.append("</section>")
        if chapter_open:
            out.append("</div>")
        body = "\n".join(out)

        # Section references, now that every section has its number.
        def number_for(match):
            ident = match.group(1)
            if ident not in self.sections:
                self.errors.append(f"{{{{{ident}}}}} names no section")
                return "?"
            return self.sections[ident]

        body = re.sub(r"\{\{([\w-]+)\}\}", number_for, body)
        return body, toc


def toc_html(toc):
    parts, open_list = [], False
    for kind, ident, number, title in toc:
        if kind == "chapter":
            if open_list:
                parts.append("</ol></li>")
            label = (
                f'<span class="toc-no">{number.replace("Chapter ", "")}</span>'
                if number
                else '<span class="toc-no"></span>'
            )
            parts.append(f'<li class="toc-chap"><a href="#{ident}">{label}{html.escape(title)}</a><ol>')
            open_list = True
        else:
            parts.append(
                f'<li><a href="#{ident}"><span class="toc-no">{number}</span>{html.escape(title)}</a></li>'
            )
    if open_list:
        parts.append("</ol></li>")
    return f'<ol class="toc">{"".join(parts)}</ol>'


# ---- Pins --------------------------------------------------------------------------------------


def digest(text):
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def firmware_commit():
    try:
        out = subprocess.run(
            ["git", "log", "-1", "--format=%h %cs", "--", "firmware"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=True,
        ).stdout.split()
        return {"commit": out[0], "date": out[1]}
    except (OSError, subprocess.CalledProcessError, IndexError):
        return {"commit": "unknown", "date": ""}


def changed_files(sources):
    if not PINS.exists():
        return list(FILES), {}
    pins = json.loads(PINS.read_text())
    changed = [p for p in FILES if pins["files"].get(p) != digest(sources[p])]
    return changed, pins


# ---- Main --------------------------------------------------------------------------------------


def build(pin=False):
    sources = read_sources()
    includes = direct_includes(sources)
    commentary = Commentary(sources, includes)
    body, toc = commentary.render((SRC / "commentary.md").read_text())
    if commentary.errors:
        for error in commentary.errors:
            print("error:", error, file=sys.stderr)
        sys.exit(1)

    if pin:
        PINS.write_text(
            json.dumps(
                {**firmware_commit(), "files": {p: digest(sources[p]) for p in FILES}},
                indent=2,
            )
            + "\n"
        )
        print(f"pinned the commentary to the firmware as it is now ({PINS.relative_to(ROOT)})")
    changed, pins = changed_files(sources)
    if changed:
        print("These firmware files changed since the commentary was pinned; check its references to them:")
        for path in changed:
            places = sorted({(a, b, s) for p, a, b, s in commentary.refs if p == path})
            listed = ", ".join(f"{a}" if a == b else f"{a}-{b}" for a, b, _ in places)
            print(f"  {path}: {listed or 'no references'}")
        print("then run: python docs/build_commentary.py --pin")

    index, name_count = index_html(sources, includes)
    files = [{"path": p, "name": short(p), "text": sources[p]} for p in FILES]
    meta = {
        "commit": pins.get("commit", "unknown") if pins else "unknown",
        "date": pins.get("date", "") if pins else "",
        "changed": changed,
        "lines": sum(commentary.line_counts.values()),
        "refs": len(commentary.refs),
        "names": name_count,
    }
    page = (SRC / "commentary.html").read_text()
    for placeholder in (
        "<!--TOC-->",
        "<!--BODY-->",
        "<!--INDEX-->",
        "/*FILES*/null",
        "/*META*/null",
    ):
        assert page.count(placeholder) == 1, f"src/commentary.html should hold {placeholder} once"
    page = (
        page.replace("<!--TOC-->", toc_html(toc))
        .replace("<!--BODY-->", body)
        .replace("<!--INDEX-->", index)
        .replace("/*FILES*/null", json.dumps(files).replace("</", "<\\/"))
        .replace("/*META*/null", json.dumps(meta))
    )
    (DOCS / "commentary.html").write_text(page)
    print(
        f"wrote {DOCS / 'commentary.html'} ({len(commentary.refs)} line references, {name_count} names indexed)"
    )


if __name__ == "__main__":
    build(pin="--pin" in sys.argv[1:])

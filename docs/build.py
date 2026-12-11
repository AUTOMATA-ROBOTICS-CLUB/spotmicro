"""Build docs/index.html, the Ophelia Field Manual, and docs/commentary.html from docs/src.

The page is one self-contained HTML file: src/page.html with the firmware maths (src/core.js)
and the simulator recordings (src/simrec.json) put in place of its two placeholders.

The commentary is built by build_commentary.py, which this runs too.

    python3 docs/build.py
"""

import json
from pathlib import Path

import build_commentary

DOCS = Path(__file__).resolve().parent
SRC = DOCS / "src"


def main():
    page = (SRC / "page.html").read_text()
    core = (SRC / "core.js").read_text()
    recordings = json.dumps(json.loads((SRC / "simrec.json").read_text()), separators=(",", ":"))
    for placeholder in ("/*CORE*/", "/*SIMREC*/null"):
        assert page.count(placeholder) == 1, f"src/page.html should hold {placeholder} once"
    page = page.replace("/*CORE*/", "\n" + core + "\n").replace("/*SIMREC*/null", recordings)
    (DOCS / "index.html").write_text(page)
    print(f"wrote {DOCS / 'index.html'}")
    build_commentary.build()


if __name__ == "__main__":
    main()

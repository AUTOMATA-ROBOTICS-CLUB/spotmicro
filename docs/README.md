# Ophelia Field Manual and firmware commentary

Two pages, each one file that opens in any browser with no server (fonts load from Google Fonts
when online). The **Field Manual** (`index.html`) explains the whole robot: hardware, commands,
the gait, body pose, leg IK, servo pulses, levelling and the simulator. The **commentary**
(`commentary.html`) reads the firmware line by line; see the end of this file.

Everything that moves on the page runs the firmware's own maths, ported to JavaScript
(`src/core.js`) from `firmware/include/*.h` and `firmware/src/robot.cpp`. You can type the same
commands as in the serial monitor and get the firmware's replies.

| File | What it is |
|---|---|
| `index.html` | the page, built: don't edit it, edit `src/` and rebuild |
| `src/page.html` | the page's HTML, CSS and drawing code |
| `src/core.js` | the firmware maths in JavaScript |
| `src/simrec.json` | walks recorded from the simulator, for the simulator section |
| `build.py` | puts `core.js` and `simrec.json` into `page.html`, writes `index.html` |
| `check_core.py` | checks `core.js` against the simulator's Python port of the firmware |
| `record_walks.py` | records `simrec.json` from the simulator |
| `commentary.html` | the commentary, built: don't edit it |
| `src/commentary.md` | the commentary's text, with its line references |
| `src/commentary.html` | the commentary page's layout, listing and highlighting |
| `src/commentary_pins.json` | the firmware files as they were when the commentary was last checked |
| `build_commentary.py` | builds `commentary.html` from the text and the firmware source |

```bash
python3 docs/build.py                                             # rebuild both pages
cd simulation && uv run --with quickjs python ../docs/check_core.py # after changing the firmware maths
cd simulation && uv run python ../docs/record_walks.py            # after changing the model or gait
```

When the firmware's walking code changes, change `src/core.js` to match (it follows
`simulation/firmware/robot_firmware.py` line for line) and run `check_core.py`. Numbers written
into the page's text (the gait sweep, the standard strides, the slippery-floor runs) come from
`uv run python -m firmware.gait_check` and need updating by hand.

## The commentary

`commentary.html` is a line-by-line commentary on the firmware, after John Lions's commentary on
Sixth Edition Unix: the commentary on the left, the source on the right, and every line number in
the text opens those lines in the listing. The listing is read from `firmware/` each time the page
is built, so it is always the real code. The text is `src/commentary.md`; the marks it uses are
described at the top of `build_commentary.py`.

Every line reference is checked when the page is built, and the build stops if one points past the
end of its file. When a firmware file changes, its line numbers can move without the reference
going out of range, so the build compares each file with `src/commentary_pins.json` and lists the
references into any file that changed (the page says so too). Check those, fix the text, then:

```bash
python3 docs/build_commentary.py --pin   # record the firmware as it is now
```

# Ophelia Field Manual

An interactive page that explains the whole robot: hardware, commands, the gait, body pose, leg
IK, servo pulses, levelling and the simulator. Open `index.html` in any browser; it is one file
and needs no server (fonts load from Google Fonts when online).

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

```bash
python docs/build.py                                              # rebuild index.html
cd simulation && uv run --with quickjs python ../docs/check_core.py # after changing the firmware maths
cd simulation && uv run python ../docs/record_walks.py            # after changing the model or gait
```

When the firmware's walking code changes, change `src/core.js` to match (it follows
`simulation/firmware/robot_firmware.py` line for line) and run `check_core.py`. Numbers written
into the page's text (the gait sweep, the standard strides, the slippery-floor runs) come from
`uv run python -m firmware.gait_check` and need updating by hand.

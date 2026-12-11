# Firmware

Arduino firmware for the ESP32-S3, built up one step at a time. Each step is a separate PlatformIO
program, so it can be flashed and checked on the real robot before moving on.
[SpotMicroESP32-Leika](https://github.com/runeharlyk/SpotMicroESP32-Leika) is the reference
implementation for each step.

## Setup

Install [PlatformIO](https://platformio.org/) (VS Code extension, or `pipx install platformio` /
`uv tool install platformio`). Wiring and pins: `../hardware/README.md`.

```bash
pio run -e i2c_scan -t upload -t monitor      # step 1
pio run -e servo_tool -t upload -t monitor    # step 2
pio run -e calibrate -t upload -t monitor     # step 3
pio run -e leg_ik -t upload -t monitor        # step 4
pio run -e robot -t upload -t monitor         # steps 5-7
```

If the serial monitor stays empty and you're using the board's native USB port, uncomment
`-D ARDUINO_USB_CDC_ON_BOOT=1` in `platformio.ini`.

Shared settings (pins, PCA9685 address, 50 Hz, safe PWM range, channel names, measured leg
dimensions) live in `include/robot_config.h`.

## Code style

C++ follows the [LLVM coding style](https://llvm.org/docs/CodingStandards.html), set in
`../.clang-format`. Format before committing:

```bash
clang-format -i src/*.cpp include/*.h     # or: uvx clang-format -i ...
```

## Build order

| Step | Goal | Status | Leika reference |
|---|---|---|---|
| 1 | **I2C check**: the ESP32-S3 sees the PCA9685 at 0x40 | ✅ `i2c_scan` | `esp32/include/peripherals/i2c_bus.h` |
| 2 | **Servos by hand**: move any servo from the serial monitor at 50 Hz | ✅ `servo_tool` | `peripherals/drivers/pca9685.h` |
| 3 | **Calibration table**: channel, centre, direction, ticks/degree per servo, saved in flash (Preferences) | ✅ `calibrate` | `peripherals/servo_controller.h` |
| 4 | **One leg**: inverse kinematics puts a foot where you ask | ✅ `leg_ik` | `include/kinematics.h` (`legIK`) |
| 5 | **Stand**: all four legs hold a level pose; rest/stand transitions | ✅ `robot` | `motion_states/stand_state.h`, `rest_state.h` |
| 6 | **Control link**: WiFi + web page / WebSocket for commands | ✅ `robot` (web page, DualSense and keyboard tested) | `src/main.cpp`, `app/` |
| 7 | **Walk**: trot gait (stance + Bezier swing) | ✅ `robot` | `motion_states/walk_state.h` |
| 8 | **Balance**: IMU levelling | ✅ `robot` | `peripherals/imu.h` |

Test the math of steps 4, 5 and 7 in `../simulation` first: it models this robot with the same
dimensions, servo strength and mass. `firmware/teleop.py` and `firmware/gait_check.py` there run
`robot`'s own walking code (ported to Python) with the same commands as the serial monitor, so a
gait (`g`) can be tried in the simulator before the robot (`../simulation/README.md`).

## servo_tool commands

| Command | Action |
|---|---|
| `c <0-15>` / `a` | select one channel (12–15 are spares) / all 12 robot servos |
| `p <pwm>` | set the pulse (70–600 ticks, `PWM_MIN`–`PWM_MAX`; 306 ≈ centre) |
| `+` `-` / `++` `--` | nudge by 1 / 10 |
| `s` | slow sweep between the limits (any command stops it) |
| `o` | outputs off (servos go limp) |
| `?` | help and current state |

Servos stay off after power-up until the first command. Remove the horns (or hold the robot up)
before sweeping: the full range can drive a leg into the body.

## calibrate commands

Every joint's centre pulse puts it in the **reference pose**: hips with the leg straight down, upper
legs vertical, knees bent at a right angle. Standing is femur −58°, knee 107°. Angles use the IK
convention: hip 0 = straight down, femur 0 = vertical (negative = back), knee 0 = straight.

| Command | Action |
|---|---|
| `j <0-11>` / `a` | select one joint / all joints |
| `h` | selection to the standing pose |
| `z` | selection to rest (body lowered to its minimum height) |
| `g <deg>` | selection to a joint angle (`h`, `z`, `g` move at `MOVE_DEG_PER_S`) |
| `+` `-` / `++` `--` | nudge the selected joint's centre by 1 / 10 ticks (the joint moves with it) |
| `k <deg>` | mark "the joint is really at `<deg>` now"; two marks ≥ 30° apart set direction, ticks/degree and centre |
| `d` | flip the selected joint's direction |
| `t <x>` | ticks per degree for the selection (MG996R ~2.2) |
| `m <0-15>` | move the selected joint to another PCA9685 channel |
| `l` | list the table, with the angle range each joint can reach inside 70–600 |
| `w` / `r` / `x` | write to flash / reload from flash / reset to `DEFAULT_CAL` in `robot_config.h` |
| `o` | outputs off |
| `i` | live body level from the GY-87 on / off |
| `i0` | zero the level: "the body is level now" (saved in flash) |

**Levelling with the GY-87.** Put the body on a flat box on the table you'll stand it on, legs
hanging free, and send `i0`. Then stand it (`a`, `h`) and send `i`: twice a second it prints which
hips are lower and by how many mm. Select a joint of the low leg(s), nudge its centre (`+` / `-`)
until the readout is level, then `w`. How the board is mounted is set by `IMU_YAW_DEG` (where its X
arrow points) and `IMU_UPSIDE_DOWN` in `robot_config.h`; ours is upside down with X to the left. To
check: tilt the nose down and the readout should say "front ... lower", the left side down "left ...
lower". Send `i0` again after changing them.

The table is loaded from flash at boot (`include/servo_cal.h`), so later steps use the saved values.
If `DEFAULT_CAL` was edited since the table was saved, the flashed firmware uses the new
`DEFAULT_CAL` instead; send `w` to save it.

## leg_ik commands

Feet are in mm in each leg's own frame: forward, outward (away from the body), up from the hip axis.
Standing is about (−5, 0, −146). Feet move in a straight line.

| Command | Action |
|---|---|
| `leg <fl\|fr\|rl\|rr\|all>` | select one leg, or all four |
| `f <fwd> <out> <up>` | move the foot to this position |
| `m <fwd> <out> <up>` | move the foot by this much |
| `h` / `z` | stand / rest |
| `p` / `o` | print positions and joint angles / outputs off |

## robot commands

`robot` (until step 7 this program was `stand`) stands, walks and levels. Standing, the body moves; the feet stay planted where they stand (`include/body_kinematics.h`). Moves run at
`SHIFT_SPEED_MM_S` and `TURN_SPEED_DEG_S`, and every part of a move arrives together. A move is
checked all the way along before it starts; if a leg would run out of reach or past a servo's safe
range, nothing moves.

| Command | Action |
|---|---|
| `h` / `z` | stand (146 mm, level) / rest (96 mm) |
| `b <mm>` | body height: hip axes above the foot centres, 96–190 |
| `s <fwd> <left>` | shift the body over the feet, ±50 mm |
| `t <roll> <pitch> <yaw>` | tilt, ±20°: pitch + = nose up, roll + = right side down, yaw + = nose left |
| `c` | centre: no shift or tilt, same height |
| `w <fwd> <left> <turn>` | walk: stride per step cycle, ±60 mm forward, ±30 mm sideways, ±15° turn (+ = left); `w` alone stops |
| `g <mm> <per s>` | gait: step height 5–40 mm (starts at 20), step cycles per second 0.5–2.5 (starts at 1) |
| `l` | levelling with the GY-87 on / off (off at startup) |
| `i` | tilt readout twice a second: measured pitch and roll, the tilt asked for, the correction |
| `i0` | zero the GY-87, standing still on a flat floor (saved to flash, same zero as calibrate's) |
| `p` / `o` | print the pose, gait, levelling, feet and joint angles / outputs off |

**Walking (step 7)** is a trot (`include/gait.h`): diagonal legs step together, each foot is on the
ground 3/4 of the cycle, and the swing and stance curves are Leika's, the same as the simulator's.
The stride is how far each planted foot slides back under the body; a foot slides it in 3/4 of a
cycle and some foot is always planted, so without slipping the body moves 4/3 of the stride per
cycle (`w 60 0 0` at 1 step per second: 80 mm/s). The stride eases to the one asked for at 40 mm/s
(10°/s for turning), so starting and stopping are gradual. Once the stride is back to zero, the feet stop at the next moment all four are down. `h`
and `z` also stop walking. A stride is checked over a whole step cycle before it is used; if a foot
runs out of reach while walking, the robot slows to a stop. The body pose (`b`, `s`, `t`) still
applies while walking.

**Levelling (step 8).** With `l` on, the GY-87 measures the body's tilt against gravity 50 times a
second (gyro and accelerometer together, `TiltFilter` in `include/imu.h`: the gyro follows quick
turns and isn't fooled by the body rocking with the steps, the accelerometer stops the gyro from
drifting), and a correction is added to the body's roll and pitch until that tilt matches the one
asked for with `t` (level, unless you tilt it). On a slope the body stays level and the legs take
up the difference. The correction moves by 1.5× the remaining difference per second standing, so it
settles in about a second, and 0.3× walking, so what is left of the rocking averages out over several
steps. (With the accelerometer alone and the fast gain, walking ran the correction to the limit in
1.5 s.) The gyro's bias is measured at power-up and with `i0`, so keep the robot still then. It is limited to ±15°, and a correction
that would take a foot out of reach is not used. Switched off, it eases back to none. Keep it off
while the feet are off the ground (on a box, in your hand): the body can't tilt then, so the
correction runs up to the limit, and the robot tilts that far once it is put down. It needs the
GY-87 zeroed once with `i0`, here (standing still on a flat floor) or in `calibrate` (body on a flat
box); the zero is kept in flash.

**WiFi control (step 6).** `robot` runs the "Ophelia" access point (`src/wifi.h`). Join it,
then either:

- open **http://192.168.4.1/** on a phone or laptop: Stand / Rest / Centre / Off buttons, walk
  sliders with a Stop button, and sliders for height, shift, tilt and the gait (`src/robot_page.h`); or
- run the Linux client `src/pc_controller.cpp` with the keyboard or a gamepad (DualSense). It uses
  a gamepad if one is connected (`./pc_controller keyboard` for the keyboard anyway):

| Key | Action |
|---|---|
| `h` / `z` / `c` / `o` | stand / rest / centre / off (DualSense: Cross / Circle / Triangle / Square) |
| arrows | shift the body 5 mm (DualSense: d-pad) |
| `PgUp` / `PgDn` | body 5 mm higher / lower (DualSense: R1 / L1) |
| `w` / `s` | nose up / down 2° (DualSense: R2 / L2) |
| `a` / `d` | left / right side down 2° |
| `q` / `e` | turn the nose left / right 2° |
| `i` / `k` | walk: stride 10 mm more forward / back |
| `j` / `l` | walk: stride 10 mm more left / right |
| `n` / `m` | walk: turn 5° more left / right |
| space | stop walking (DualSense: PS button) |
| `v` | levelling on / off (DualSense: Options) |
| DualSense right stick | up / down: walk forward / back, left / right: turn (full stick = 60 mm, 15°) |

The left stick is not used (ours drifts), so sideways walking is on the keys and the web page only.
The client repeats the stick's stride every 100 ms while it is pushed; if the robot hears nothing
for 0.5 s (WiFi lost, client closed), it stops walking.

Build and run the client (from `firmware/`). It works on Ubuntu 24.04 and newer; install the
compiler first if needed (`sudo apt install g++`), and build it on the computer that runs it, since
a binary built on a newer Ubuntu won't start on an older one:

```bash
g++ -std=c++17 -Wall -o src/pc_controller src/pc_controller.cpp && sudo src/pc_controller
```

Pair the DualSense first (Settings > Bluetooth; hold Create and PS until the light bar flashes).

They all send the same commands as the serial monitor, which keeps working alongside.

PC tests of the body and gait math (from `firmware/`):

```bash
g++ -std=c++17 -Wall -I include -o pc_test/body_kinematics_test pc_test/body_kinematics_test.cpp && pc_test/body_kinematics_test
g++ -std=c++17 -Wall -I include -o pc_test/gait_test pc_test/gait_test.cpp && pc_test/gait_test
```

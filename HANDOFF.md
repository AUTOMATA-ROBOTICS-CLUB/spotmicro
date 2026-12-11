# Handoff: Ophelia, our SpotMicro (2026-12-02)

State of the robot and the code after the work up to commit `2fcca8a`, and what to do next.

## Hardware

- ESP32-S3 WROOM camera board (N8R8), PCA9685 at 0x40, 12 × MG996R.
- Parts: Kubina's SpotMicroESP32 with robjk's reinforced shoulders.
- I2C:
  - servo bus (`Wire`): SDA 21, SCL 47;
  - GY-87 IMU on its own bus (`Wire1`): **SDA 41, SCL 42** (moved from 11/10 on 2026-12-03: those are camera pins). MPU6050 at 0x68, BMP180 at 0x77.
- Left and right legs: channels 0-2 (front) and 6-8 (rear) are the robot's **right** legs, 3-5 and
  9-11 its left (swapped in `DEFAULT_CAL` on 2026-12-07; before that the code had them the wrong
  way round, so roll, yaw, sideways walking and turning were mirrored).
- The GY-87 is mounted upside down with its X arrow to the robot's left: `IMU_UPSIDE_DOWN = true`,
  `IMU_YAW_DEG = 90` in `robot_config.h` (2026-12-07; before that, tipping left read as "front").
- A power problem (servo supply sagging) caused a "wrong" stance that looked like bad calibration.
  It is fixed. Check the servo rail stays ~6 V under load before chasing calibration again.
- New part: `hardware/print/mods/Shoulder_Joint_Servo_Cap_Extended_circle_horn.stl`.
  - robjk's extended shoulder cap with a round metal-horn pocket: 20.5 mm across, 2.5 mm plate, 9 mm spline hole.
  - 4 × M3 clearance holes (3.3 mm) on a 14 mm circle.
  - Holds the **femur** horns. Printed and fitted on all 4 legs (2026-12-08).
- The **hip** horns (in `Outer_Shoulder`) and **knee** horns (in `Limb_Servohorn_Mount_long_v4`)
  still sit in Kubina's star-horn pockets.

## Firmware (`firmware/`, PlatformIO)

Run from the repo root with `-d firmware`. Close any open serial monitor (Ctrl+C) before uploading,
or the upload fails with "port is busy".

```bash
pio run -d firmware -e i2c_scan -t upload -t monitor    # step 1: both I2C buses
pio run -d firmware -e calibrate -t upload -t monitor   # step 3: calibration table
pio run -d firmware -e leg_ik -t upload -t monitor      # step 4: leg IK
pio run -d firmware -e robot -t upload -t monitor       # steps 5-7: stand, WiFi, walk
```

### Calibration (`calibrate`)

- Reference pose: hip 0 (leg straight down), femur 0 (vertical), knee 90.
- Standing pose: 0 / −58 / 107. Rest pose: 0 / −76 / 136.
- `pulse = centre + dir × ticksPerDeg × (angle − reference)`.
- Table in flash (Preferences "servocal", `CAL_VERSION` 2). It overrides `DEFAULT_CAL` in `include/robot_config.h`,
  unless `DEFAULT_CAL` was edited after the table was saved: then the new defaults load (no `x` needed).
- `DEFAULT_CAL` and the flash table currently match:

  | Leg | hip | femur | knee |
  |---|---|---|---|
  | FL | 306 (+1) | 300 (+1) | 390 (+1) |
  | FR | **472** (−1) | **322** (−1) | 205 (−1) |
  | RL | **332** (−1) | **287** (+1) | 390 (+1) |
  | RR | 345 (+1) | **328** (−1) | 225 (−1) |

  All joints use 2.2 ticks/deg. The rear femurs were moved 22° back on 2026-11-30, because the rear
  feet stood in front of their shoulders. On 2026-12-03, the angles tuned by eye with `g` at the
  standing pose were folded into the centres. Older tables: `firmware/calibration_backups.md`.
- `w` now reads the table back and prints "read back OK" or "saving FAILED".
- **Common mistake:** `g <deg>` changes only the angle a joint is sent to; `w` does not save it.
  To change calibration, nudge the centre with `+` / `-` (`++` / `--` for 10) at the pose, then `w`.
- Level readout:
  - `i` toggles a live readout of which hips are lower and by how many mm.
  - `i0` zeroes it and saves the zero in flash.
  - The readout is relative to the last `i0`, so do `i0` with the body lying flat on the table.
  - Stop the readout with `i` before typing other commands, or output lines mix with your input.

### Leg IK (`leg_ik`)

- Feet in mm: forward, outward and up from the hip axis. Standing is (−5, 0, −146).
- Commands:
  - `leg <fl|fr|rl|rr|all>` selects legs;
  - `f x y z` goes to a position;
  - `m dx dy dz` moves by an offset;
  - `h` stand, `z` rest, `p` print, `o` off.
- PC test (`firmware/pc_test/leg_kinematics_test.cpp`) passes.
- Checked on the robot (2026-12-03): each foot lifts and moves forward 30 mm as commanded.

### Robot (`robot`, steps 5-8; was `stand` before step 7)

- Moves the whole body with the feet planted: `h` stand, `z` rest, `b <mm>` height,
  `s <fwd> <left>` shift, `t <roll> <pitch> <yaw>` tilt, `c` centre, `p` print, `o` off.
- Math in `include/body_kinematics.h`; PC test `firmware/pc_test/body_kinematics_test.cpp` passes.
- Limits: height 96–190 mm, shift ±50 mm, tilt ±20°. Every move is checked along its whole path.
- Checked on the robot (2026-12-03): height, tilt, yaw and shift all move the right way.
- WiFi control (step 6): join the "Ophelia" AP, then open http://192.168.4.1/ (buttons and
  sliders) or run `src/pc_controller.cpp` (keys: arrows shift, PgUp/PgDn height, W/S pitch,
  A/D roll, Q/E yaw). The web page works on the robot (2026-12-03), the keys too (2026-12-08).
- Walk (step 7): a trot, `include/gait.h` (Leika's curves, matched against the simulator in
  `pc_test/gait_test.cpp`). `w <fwd> <left> <turn>` per step cycle (±60 mm, ±30 mm, ±15°), `w` stops,
  `g <mm> <per s>` step height and rate (start 20 mm, 1/s). Web page: Walk sliders + Stop; keys:
  I/K, J/L, N/M, space. Walks forward, sideways and turns on the robot (2026-12-03); the keys work
  too (2026-12-08).
- DualSense (`pc_controller`): right stick walks forward / back and turns (the left stick drifts,
  so it is not used), d-pad shifts, Cross / Circle stand / rest, PS stops. The robot stops walking
  if the stick's stride stops arriving for 0.5 s. Works on the robot (2026-12-07).
- Level (step 8): `l` (web page Level button, V key, DualSense Options) turns on levelling: the
  GY-87's pitch and roll correct the body's tilt until it matches `t` against gravity, settling in
  under a second, at most ±15°. `i` shows the measured tilt, `i0` zeroes the GY-87 standing on a flat floor (same zero as calibrate
  `i0`). Works on the robot (2026-12-08): standing on a board tipped ~4° nose down, the body was
  level again in about 1.5 s. Keep it off with the feet off the ground (the correction runs to
  ±15° when the body can't tilt).

## Next steps

1. ~~**Fix the GY-87 wiring.**~~ Done (2026-12-07): on GPIO 41 / 42, `i2c_scan` finds the MPU6050
   (0x68) and BMP180 (0x77).
2. ~~**Check the GY-87 directions.**~~ Done (2026-12-07): upside down, X arrow to the left; the
   readout says "front … lower" with the nose down and "left … lower" with the left side down.
3. ~~**Recheck the directions after the left/right swap.**~~ Done (2026-12-07): tilt (`t`), shift
   (`s`) and turning with the DualSense all go the right way.
4. ~~**Put PWM_MIN back.**~~ Set to 70 (2026-12-08). 100 would refuse full-stride walking and tilts
   past ~15°: the RR femur (channel 7, centre 287) needs ~90 ticks at the end of a full stride and
   ~78 for a 20° tilt. Every other servo stays above ~104. If that femur ever needs more room,
   move its horn one spline tooth (14.4°, ~32 ticks) and recalibrate it.
5. **Tune the gait** with `g` (step height, rate) if it needs it on other floors. Try it in the
   simulator first: `uv run python -m firmware.gait_check --sweep` (in `simulation/`) measures every step height and
   rate with the robot's own walking code (2026-12-10). It suggests `g 20 1.5` (98 mm/s); at 2 per
   second and faster the MG996Rs fall behind. `--friction 0.4` for a slippery floor.
6. ~~**Try the `pc_controller` keyboard keys.**~~ They work with `robot` (2026-12-08), as does the
   DualSense (2026-12-07).
7. ~~**Step 8 (levelling).**~~ Works standing on a tipped board (2026-12-08). Walking with it on,
   using the accelerometer alone, made the body rock and run to ±15° in 1.5 s, so the tilt now
   comes from the gyro and accelerometer together (`TiltFilter`, `include/imu.h`) and the
   correction moves 5× slower while walking. Tried on the robot (2026-12-08): walking ±5 mm with
   levelling on, the filtered tilt stayed within ±2° while the accelerometer alone swung ±8°, and the
   correction stayed steady (±0.5°); the filtered tilt follows the accelerometer's sign.
   Still to do: a guard so the correction doesn't run to ±15° while the feet are off the ground.
8. ~~Print and fit the circle-horn shoulder caps (femurs).~~ Done (2026-12-08). Still star-horn
   pockets: the hips (`Outer_Shoulder`) and knees (`Limb_Servohorn_Mount_long_v4`). Make
   circle-horn versions if those servos get metal horns too.

## Conventions

- C++: LLVM style, `uvx clang-format -i` on changed `.cpp` / `.h` files before committing.
- Code should be readable: descriptive names, math explained in comments.
- Commits:
  - author Ebrahim Haji;
  - no AI co-author lines, no emojis;
  - commit to `main`, no pull requests.
- Docs: `firmware/docs/leg_kinematics.pdf` explains the IK, the calibration math and the reference pose.

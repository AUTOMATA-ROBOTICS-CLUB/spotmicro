# Ophelia simulation — MuJoCo, gait tuning and residual-gait training

MuJoCo physics + Gymnasium + Stable-Baselines3 PPO for training a **residual walking policy**
on Ophelia, our SpotMicro ESP32 quadruped (`SPOTMICRO_ESP32` firmware variant). The baseline is the ESP32 firmware gait ported to NumPy; the
policy learns only small per-foot corrections on top (`residual_pure`, à la spot_mini_mini D2 /
the Hexapod project). A zero action reproduces the firmware gait, so training starts from a
working gait and only learns stabilization.

Managed with **uv** (Python ≥ 3.13).

```bash
uv sync
```

## Layout

Run everything from this folder, scripts with `uv run python -m <folder>.<script>`. Each folder
holds its scripts together with the code they use.

```
firmware/                our robot's own firmware code in the simulator (start here)
  teleop.py              viewer; type the robot's serial commands in the terminal
  gait_check.py          measure strides and gaits (step height, rate) without a window
  robot_firmware.py      robot.cpp's walking code in Python
  firmware_sim.py        runs it on the model, every 20 ms as on the robot
reference_gait/          Leika's gait (speeds in m/s), the simulator's original gait
  teleop.py              viewer; drive with the arrow keys
  replay_gait.py         walk one way and check it (--headless: every direction)
  optimize_gait.py       fit the speed -> stride map, writes model/gait_coef.json
  demo.py                the stand / walk / rest interface
  firmware_gait.py       Leika's gait and leg IK, and the measured leg sizes the model is built from
  robot.py, constants.py the stand / walk / rest interface
training/                a walking policy (PPO) on top of Leika's gait
  train.py               train, saving to runs/
  eval_policy.py         watch or measure a trained policy
  quadruped_mj_env.py    the training environment
  domain_rand.py         random changes to the model and sensors while training
sim/                     shared by all of the above
  mj_runtime.py          loads the model, sends joint angles to the servos, steps the physics
  terrain.py             bumpy ground (--terrain)
model/                   the robot model
  scene.xml              the model (generated; scene_terrain.xml: on bumpy ground)
  meshes/                printed parts and servos (STL)
  generate_scene.py      builds scene.xml from the leg sizes, masses and servo settings
  fit_print_meshes.py    places the printed parts on Kubina's assembly (print_parts.json)
  extract_assembly.py    makes reference/assemblies.zip from the FreeCAD files
  gait_coef.json         Leika's speed -> stride map (from reference_gait/optimize_gait.py)
tests/                   uv run python -m pytest -q
```

## The robot's own firmware code

`reference_gait/firmware_gait.py` is Leika's gait: it takes speeds in m/s and picks its own stride
and step rate. Our robot's firmware (`firmware/src/robot.cpp`, steps 5-7) walks differently: a
stride in mm per step cycle, a step rate set with `g`, 146 mm standing height. To try a gait here
before the robot, `firmware/robot_firmware.py` is that firmware code ported to Python, taking the
robot's serial-monitor commands (`h`, `z`, `b`, `s`, `t`, `c`, `w`, `g`, `p`) and giving the same joint
angles, every 20 ms as on the robot. It reads its numbers (leg sizes, limits, speeds, `DEFAULT_CAL`,
the swing curve) from the firmware's files, so changes there reach the simulator without copying.
`tests/test_robot_firmware.py` builds the firmware's headers with g++ and checks the port gives
the same feet, angles and pulses. Not ported: levelling (step 8), WiFi, and `o`, `l`, `i`, `i0`.

```bash
uv run python -m firmware.teleop                         # viewer; type robot commands in the terminal
uv run python -m firmware.gait_check                     # measure the standard strides
uv run python -m firmware.gait_check --gait 30 1.5       # ...at 30 mm steps, 1.5 per second
uv run python -m firmware.gait_check --sweep             # every step height and rate, "w 60 0 0"
uv run python -m firmware.gait_check --run "b 160" "w 40 0 5"   # your own commands
```

`firmware/teleop.py`: arrow keys and Page Up / Down in the viewer change the stride like the Linux
client's keys, Enter stops, Delete puts the robot back. `--friction 0.4` makes the floor slippery
(both scripts).

`firmware/gait_check.py` lets the stride ease in, then measures whole step cycles: distance and
turn per cycle (and the share of the no-slip distance, 4/3 of the stride), speed, the largest roll and pitch, the
largest servo lag, how often servos are at full torque, and the lowest and highest pulse with
`DEFAULT_CAL`. First results at the starting gait (20 mm, 1 per s, 2026-12-10):

- Without slipping the body moves 4/3 of the stride per cycle: each planted foot slides one stride
  in its 3/4 of the cycle, and some foot is always planted. The robot makes 82% of that forward,
  115% backward, 97% sideways and 101% turning (20.2° per cycle for `w 0 0 15`).
- Turning on the spot and walking sideways also creep ~8 mm back per cycle.
- Sweep at `w 60 0 0` (80 mm per cycle without slipping): with 10-20 mm steps, up to 1.5 per
  second makes 77-103% of it (96-97 mm/s at 1.5); at 2 and 2.5 per second it drops to 0-44%, with
  servos at full torque 15-23% of the time. 30-40 mm steps still make 85% at 2 per second (136-137
  mm/s), but with servos at full torque 22-33% of the time; at 0.5 per second they rock the most
  (up to 11.5° pitch) and make only 14-32%. `g 20 1.5` (97 mm/s, 12% full torque) is worth trying
  on the robot.
- Pulses stay within 100-515, inside `PWM_MIN` 70.

## Architecture

```
command [vx, vy, yaw]  ->  analytic_gait_action  ->  firmware gait (phase clock, trot
                                                     offsets, stance + 12-pt Bezier swing)
   -> Cartesian foot targets (base frame)  + policy residual (12-D, ±30 mm)
   -> firmware legIK  ->  12 joint angles  ->  MuJoCo position actuators (100 Hz control)
```

- `reference_gait/firmware_gait.py` — NumPy port of Leika's `esp32/.../walk_state.h` + its firmware `legIK`
  from `esp32/include/kinematics.h` (verified to 0.0 mm against MuJoCo forward kinematics) +
  command→gait map.
- `sim/mj_runtime.py` — MuJoCo runtime wrapper (load model, IK→ctrl, IMU/contacts).
- `training/domain_rand.py` — per-episode/step domain randomization for sim-to-real.
- `training/quadruped_mj_env.py` — Gymnasium env; 12-D residual action, 38-D hardware-only
  observation (gravity-in-body, gyro, rpy, prev joint cmd, gait phase, command, prev action),
  ANYmal-style exponential velocity/yaw tracking reward.
- `model/` — MJCF `scene.xml` / `scene_terrain.xml` (generated by
  `generate_scene.py`), the printed-part and servo meshes placed by `fit_print_meshes.py`
  (`print_parts.json`), tuned `gait_coef.json`.
- `reference_gait/` — high-level `Robot` façade (`stand`/`walk`/`rest`) over the sim.

The model is the printed robot: Michael Kubina's SpotMicroESP32
([GitHub](https://github.com/michaelkubina/SpotMicroESP32), GPL-3.0; long knee mounts, SZBK07
electronics plate) with robjk's reinforced shoulders and medium rear cover
([Thingiverse 4937631](https://www.thingiverse.com/thing:4937631), CC BY), and MG996R servos. Each
MuJoCo joint angle equals the firmware's legIK angle; the leg/body dimensions are **measured in
Kubina's assembled model**, and come out close to Leika's `SPOTMICRO_ESP32` `KinConfig`
(`esp32/include/kinematics.h`), which is built on the same design:

| Dimension (mm) | Measured | Firmware |
|---|---|---|
| Body length L (front ↔ rear femur axes) | 205.9 | 207.5 |
| Body width W (left ↔ right hip axes) | 78.0 | 78.0 |
| Coxa (hip axis → leg plane, sideways) | 60.9 | 60.5 |
| Coxa offset (hip axis → femur axis, down) | 10.0 | 10.0 |
| Femur (femur axis → knee axis) | 111.0 | 111.2 |
| Tibia (knee axis → foot-tip arc centre) | 118.0 | 118.5 |
| Foot tip radius (arc centre → ground) | 19.9 | – |

How they were measured: Kubina's FreeCAD assembly holds every part, servo and foot in place. The
joint axes are the servo output gears and shoulder pins, the foot is the arc its tread lies on
(averaged over the four legs). Each print STL was fitted onto its counterpart in the assembly (ICP,
~0.2–0.8 mm RMS), and robjk's parts onto the Kubina parts they replace. robjk's shoulder cover and
extended servo cap keep their pose from robjk's own FreeCAD file, with the cap's arm pointing up.

Masses (~2.13 kg total) = printed parts (~865 g: 20% PLA infill, the hull covers solid as Kubina
prints them) + 12 MG996R (servo meshes from Kubina's assembly) + 2S 2200 mAh LiPo + electronics +
hardware (estimates in `generate_scene.py`). Servo strength is MG996R (~11 kg·cm).

To rebuild after changing parts or the skeleton (constants in `reference_gait/firmware_gait.py`):

```bash
uv run --with trimesh python -m model.fit_print_meshes   # needs the print STLs
uv run python -m model.generate_scene
```

`fit_print_meshes.py` (~15 min) reads the STLs from `hardware/print` (or a folder passed as an
argument) and the assembled models from `reference/assemblies.zip`. It prints the skeleton it
measures next to the constants. Only the masses, servo settings and colours (in
`generate_scene.py`) need the second command alone. `reference/assemblies.zip` is made by
`extract_assembly.py` from Kubina's `assembly/spotmicroesp32_assembled_quick_and_dirty.FCStd` and
robjk's two `.FCStd` files (see its docstring; needs `cadquery-ocp`).

## Commands

```bash
uv run python -m reference_gait.firmware_gait   # IK/FK self-test + stance angles
uv run python -m reference_gait.replay_gait --headless    # validate the zero-residual gait (all directions)
uv run python -m reference_gait.replay_gait --vx 0.1      # watch the baseline gait in the viewer
uv run python -m reference_gait.teleop                    # drive it: arrow keys in the viewer, `help` in the terminal

uv run python -m reference_gait.optimize_gait --iters 30  # calibrate command->gait map -> gait_coef.json

uv run python -m training.train --smoke                                   # pipeline sanity run
uv run python -m training.train --randomize --zero-final --init-std 0.3 \
    --curriculum --resample-steps 300 --timesteps 5_000_000 --num-envs 16

uv run python -m training.eval_policy runs/residual_pure_dr --vx 0.1         # watch a trained policy
uv run python -m reference_gait.demo                                          # high-level API demo

uv run python -m pytest -q                                          # regression tests
```

Uneven ground: pass `--terrain 0.02` to `training/train.py` to train on the heightfield scene
(`scene_terrain.xml`) with per-episode random bumps up to the given height in metres. The policy
is blind (IMU only, no exteroception), so terrain only enters through proprioception.

TensorBoard: `uv run tensorboard --logdir runs`. Watch `terms/r_vel` (tracking) rise and
`terms/p_res` (residual magnitude) stay small — the policy should stabilize, not replace, the gait.

## Follow-ups (out of scope here)

- **Sim-to-real export**: bake actor + VecNormalize stats + analytic gait map into a C++ header
  for the ESP32 (see Hexapod's `export_policy.py`).
- Weigh the real robot's sections and update the estimates in `generate_scene.py`.
- Update the firmware `KinConfig` to the measured dimensions so the real robot matches the sim.

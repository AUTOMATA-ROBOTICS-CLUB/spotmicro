"""Walk the simulated robot with its own firmware code, and measure how well each stride works.

This is for tuning the gait (`g <step height> <steps per s>`) before trying it on the robot.
Each test sends robot commands, waits for the stride to ease in, then measures whole step cycles:

  moved    how far the body went per step cycle (forward, left mm, turn deg), and the share of
           how far it would go without slipping: each planted foot slides one stride in its
           STANCE_FRACTION (3/4) of the cycle and some foot is always planted, so 4/3 of the stride
  speed    mm/s along the stride asked for (deg/s when only turning)
  rocking  the largest roll and pitch while walking (deg)
  lag      the largest gap between a servo's target and where it is (deg)
  torque   the share of the time servos spend at full torque (the MG996R's stall torque in the
           model); when it climbs and the share moved drops, the servos can't keep up
  pulses   the lowest and highest servo pulse with DEFAULT_CAL (the robot allows PWM_MIN..PWM_MAX)

Examples:
  uv run python -m firmware.gait_check                          # the standard strides, starting gait
  uv run python -m firmware.gait_check --gait 30 1.5            # ...at 30 mm steps, 1.5 per second
  uv run python -m firmware.gait_check --run "b 160" "w 40 0 5" # your own commands
  uv run python -m firmware.gait_check --sweep                  # every step height and rate, "w 60 0 0"
  uv run python -m firmware.gait_check --sweep --run "w 0 0 15" # ...turning
  uv run python -m firmware.gait_check --friction 0.4           # a slippery floor
"""

import argparse
import math

import numpy as np

from firmware import robot_firmware as rf
from firmware.firmware_sim import FirmwareSim
from sim.mj_runtime import SpotMicroSim

STANDARD_TESTS = {
    "forward": ["w 60 0 0"],
    "back": ["w -60 0 0"],
    "left": ["w 0 30 0"],
    "right": ["w 0 -30 0"],
    "turn left": ["w 0 0 15"],
    "turn right": ["w 0 0 -15"],
    "forward + turn": ["w 40 0 10"],
}
SWEEP_HEIGHTS_MM = (10, 20, 30, 40)
SWEEP_RATES_HZ = (0.5, 1.0, 1.5, 2.0, 2.5)
SETTLE_S = 3.0  # the stride eases in at 40 mm/s (10 deg/s), so a full one takes 1.5 s
REFUSED = ("not ", "usage", "unknown", "isn't")


def measure(fs: FirmwareSim, commands: list[str], gait: tuple[float, float], cycles: int) -> dict:
    """Runs one test from a fresh standing robot. Returns the measurements, or {"error": ...}."""
    fs.reset()
    for line in [f"g {gait[0]:g} {gait[1]:g}"] + commands:
        reply = fs.command(line)
        refusal = [r for r in reply.splitlines() if r.startswith(REFUSED)]
        if refusal:
            return {"error": f"'{line}': {refusal[0]}"}
    messages = fs.run(SETTLE_S)

    asked = fs.robot.stride_target
    previous_forward, previous_left, _ = fs.position()
    _, _, previous_yaw = fs.tilt()
    # Added up a step at a time: the distance along the way the robot faces at each moment (so
    # a curve counts as forward, not partly sideways), and the turn (so it can pass 180 deg).
    along = across = turned = 0.0
    worst_roll = worst_pitch = worst_lag = 0.0
    full_torque = samples = 0
    lowest_pulse, highest_pulse = math.inf, -math.inf
    for _ in range(round(cycles / fs.robot.step_rate / rf.UPDATE_S)):
        message = fs.step()
        if message:
            messages.append(message)
        if fs.fallen():
            return {"error": "fell over", "messages": messages}
        roll, pitch, yaw = fs.tilt()
        forward, left, _ = fs.position()
        step_forward, step_left = forward - previous_forward, left - previous_left
        facing = math.radians(yaw)
        along += step_forward * math.cos(facing) + step_left * math.sin(facing)
        across += -step_forward * math.sin(facing) + step_left * math.cos(facing)
        turned += (yaw - previous_yaw + 180) % 360 - 180
        previous_forward, previous_left, previous_yaw = forward, left, yaw
        worst_roll, worst_pitch = max(worst_roll, abs(roll)), max(worst_pitch, abs(pitch))
        worst_lag = max(worst_lag, fs.joint_lag())
        full_torque += fs.servos_at_full_torque()
        samples += len(fs.max_torque)
        pulses = np.array(fs.robot.pulses)
        lowest_pulse, highest_pulse = min(lowest_pulse, pulses.min()), max(highest_pulse, pulses.max())

    moved = rf.Stride(along / cycles, across / cycles, turned / cycles)
    return {"asked": asked, "moved": moved, "share": share_of_no_slip(asked, moved),
            "speed": speed(asked, moved, fs.robot.step_rate), "roll": worst_roll, "pitch": worst_pitch,
            "lag": worst_lag, "torque": 100 * full_torque / samples, "pulses": (lowest_pulse, highest_pulse),
            "messages": messages}


def share_of_no_slip(asked: rf.Stride, moved: rf.Stride) -> float | None:
    """How much of the no-slip distance (stride / STANCE_FRACTION per cycle) the body made good
    (%): along the stride if it moves, the turn if it only turns."""
    length = math.hypot(asked.forward, asked.left)
    if length > 0:
        along_stride = (moved.forward * asked.forward + moved.left * asked.left) / length
        return 100 * along_stride / (length / rf.STANCE_FRACTION)
    if asked.turn != 0:
        return 100 * moved.turn / (asked.turn / rf.STANCE_FRACTION)
    return None


def speed(asked: rf.Stride, moved: rf.Stride, step_rate: float) -> str:
    length = math.hypot(asked.forward, asked.left)
    if length > 0:
        return f"{(moved.forward * asked.forward + moved.left * asked.left) / length * step_rate:.0f} mm/s"
    return f"{moved.turn * step_rate:.1f} deg/s"


def summary(result: dict) -> str:
    if "error" in result:
        return result["error"].upper() if result["error"] == "fell over" else f"refused {result['error']}"
    m = result["moved"]
    share = "" if result["share"] is None else f"{result['share']:3.0f}%"
    return (f"{m.forward:6.1f} {m.left:6.1f} {m.turn:6.1f}  {share:>4s}  {result['speed']:>10s}  "
            f"{result['roll']:4.1f} {result['pitch']:4.1f}  {result['lag']:4.1f}  {result['torque']:5.1f}%  "
            f"{result['pulses'][0]:.0f}-{result['pulses'][1]:.0f}")


HEADER = "moved per cycle         share       speed  rocking   lag  torque  pulses\n" \
         "   fwd   left   turn                      roll pitch deg"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gait", nargs=2, type=float, metavar=("MM", "PER_S"),
                    default=(rf.FW["START_STEP_HEIGHT_MM"], rf.FW["START_STEP_RATE_HZ"]),
                    help="step height (mm) and steps per second, as 'g' (default: the robot's starting gait)")
    ap.add_argument("--run", nargs="+", metavar="COMMAND", help="robot commands to test instead of the standard ones")
    ap.add_argument("--sweep", action="store_true",
                    help="test every step height and rate (with --run's commands, or 'w 60 0 0')")
    ap.add_argument("--cycles", type=int, default=4, help="step cycles to measure (default 4)")
    ap.add_argument("--friction", type=float, help="floor friction (default 1; wood ~0.5, tiles ~0.4)")
    args = ap.parse_args()

    sim = SpotMicroSim()
    if args.friction is not None:
        sim.set_floor_friction(args.friction)
    fs = FirmwareSim(sim)
    print(f"PWM range {rf.FW['PWM_MIN']:.0f}-{rf.FW['PWM_MAX']:.0f}")

    if args.sweep:
        commands = args.run or ["w 60 0 0"]
        print(f"sweep: {' | '.join(commands)}\n")
        print(f"height rate  {HEADER.splitlines()[0]}\n  mm   /s    {HEADER.splitlines()[1]}")
        for height in SWEEP_HEIGHTS_MM:
            for rate in SWEEP_RATES_HZ:
                result = measure(fs, commands, (height, rate), args.cycles)
                print(f"{height:4.0f} {rate:5.1f}  {summary(result)}")
        return

    tests = {" | ".join(args.run): args.run} if args.run else STANDARD_TESTS
    print(f"gait: steps {args.gait[0]:g} mm high, {args.gait[1]:g} per s\n")
    width = max(len(name) for name in tests) + 2
    print(f"{'':{width}s}{HEADER.splitlines()[0]}\n{'':{width}s}{HEADER.splitlines()[1]}")
    for name, commands in tests.items():
        result = measure(fs, commands, tuple(args.gait), args.cycles)
        print(f"{name:{width}s}{summary(result)}")
        for message in dict.fromkeys(result.get("messages", [])):  # each one once
            print(f"{'':{width}s}robot: {message}")


if __name__ == "__main__":
    main()

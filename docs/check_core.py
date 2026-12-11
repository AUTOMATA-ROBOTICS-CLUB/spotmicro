"""Check the page's firmware maths (src/core.js) against the simulator's Python port.

The Python port (simulation/firmware/robot_firmware.py) is itself tested against the C++, so if
these agree the page moves exactly as the robot would. Runs core.js in QuickJS and compares, for
two body poses, four strides, four step phases and all four legs: the foot in the leg frame, the
joint angles and the pulses. Then sends both the same commands and 200 updates.

    cd simulation && uv run --with quickjs python ../docs/check_core.py
"""

import json
import sys
from pathlib import Path

import numpy as np
import quickjs

DOCS = Path(__file__).resolve().parent
sys.path.insert(0, str(DOCS.parent / "simulation"))
from firmware import robot_firmware as rf

PHASES = [0, 0.3, 0.8, 0.95]
COMMANDS = ["w 70 0 0", "t 0 25 0", "w 60 0 0", "b 300"]

JS_CASES = """(function () {
  const O = OPH, rows = [], chainErrors = [];
  const poses = [O.standPose(), {forward: 10, left: -5, height: 130, roll: 5, pitch: -8, yaw: 3}];
  const strides = [{forward: 40, left: 0, turn: 0}, {forward: 30, left: 10, turn: 5},
                   {forward: -60, left: 0, turn: 0}, {forward: 0, left: 0, turn: -15}];
  for (const pose of poses) for (const stride of strides) for (const phase of PHASES) {
    O.feet(pose, true, phase, stride, 20).legs.forEach((leg, i) => {
      rows.push([leg.inLeg.forward, leg.inLeg.outward, leg.inLeg.up,
                 leg.angles.hip, leg.angles.femur, leg.angles.knee, ...leg.pulses]);
      // the leg's own forward kinematics should put the foot back where it was asked to go
      const foot = O.bodyToGround(O.legFrameToBody(i, O.legPoints(leg.angles)[3]), pose);
      chainErrors.push(Math.hypot(foot.forward - leg.foot.forward, foot.left - leg.foot.left, foot.up - leg.foot.up));
    });
  }
  const robot = new O.Firmware();
  const replies = COMMANDS.map((c) => robot.command(c));
  for (let i = 0; i < 200; i++) robot.update();
  return JSON.stringify({rows, chainError: Math.max(...chainErrors), replies, phase: robot.phase,
                         pulses: robot.state.legs.map((leg) => leg.pulses)});
})()"""


def python_rows():
    robot = rf.RobotFirmware()
    robot.step_height = 20
    poses = [robot.stand_pose(), rf.BodyPose(10, -5, 130, 5, -8, 3)]
    strides = [rf.Stride(40, 0, 0), rf.Stride(30, 10, 5), rf.Stride(-60, 0, 0), rf.Stride(0, 0, -15)]
    rows = []
    for pose in poses:
        for stride in strides:
            for phase in PHASES:
                angles, pulses = robot.feet_angles(pose, True, phase, stride)
                for leg in range(rf.LEG_COUNT):
                    foot = rf.ground_foot(leg, robot.foot_forward)
                    offset = rf.foot_offset(leg, phase, stride, robot.foot_forward, 20, 2)
                    foot = rf.Vector3(foot.forward + offset.forward, foot.left + offset.left, foot.up + offset.up)
                    in_leg = rf.foot_in_leg_frame(leg, pose, foot)
                    a = angles[leg]
                    rows.append([in_leg.forward, in_leg.outward, in_leg.up, a.hip, a.femur, a.knee, *pulses[leg]])
    return rows


def main():
    context = quickjs.Context()
    context.eval("var module = undefined;")
    context.eval((DOCS / "src" / "core.js").read_text())
    context.eval(f"var PHASES = {json.dumps(PHASES)}, COMMANDS = {json.dumps(COMMANDS)};")
    js = json.loads(context.eval(JS_CASES))

    difference = np.abs(np.array(js["rows"]) - np.array(python_rows())).max()
    robot = rf.RobotFirmware()
    for line in COMMANDS:
        robot.command(line)
    for _ in range(200):
        robot.update()

    print(f"{len(js['rows'])} cases, largest difference from the Python port: {difference:.2g}")
    print(f"foot back through the leg's own kinematics: within {js['chainError']:.2g} mm")
    print("replies:", js["replies"])
    print(f"after 200 updates: phase {js['phase']:.4f} (Python {robot.phase:.4f}), "
          f"pulses {'equal' if js['pulses'] == robot.pulses else 'DIFFERENT'}")
    ok = difference < 1e-6 and js["chainError"] < 1e-6 and js["pulses"] == robot.pulses
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

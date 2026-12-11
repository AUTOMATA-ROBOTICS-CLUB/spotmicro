"""Tests for the robot firmware's walking code ported to Python (src/firmware/robot_firmware.py).

The port must give the same feet, joint angles and pulses as the C++ it was ported from, so a
gait tried in the simulator behaves the same on the robot: test_matches_the_cpp builds a small
program from the firmware's own headers and compares the two.
Run: `uv run python -m pytest -q`.
"""

import shutil
import subprocess

import mujoco
import numpy as np
import pytest

from src.firmware import robot_firmware as rf
from src.firmware.firmware_sim import FirmwareSim, joint_targets
from src.sim.mj_runtime import JOINT_NAMES, MODEL_PATH

POSES = [None, rf.BodyPose(10, -5, 130, 5, -8, 3)]  # None: the standing pose
STRIDES = [rf.Stride(40, 0, 0), rf.Stride(30, 10, 5), rf.Stride(-60, 0, 0), rf.Stride(0, 0, -15)]
PHASES = [0.0, 0.3, 0.8, 0.95]
STEP_HEIGHT, STEP_DEPTH = 20.0, 2.0

# Prints, for every pose, stride, phase and leg: the foot in the leg frame, whether the leg
# reaches it, the joint angles and the pulses. servo_cal.h reads flash with the ESP32's
# Preferences; the stand-in below lets it build on a PC.
CPP_PROGRAM = r"""
#include <cstdio>
#include "gait.h"
#include "servo_cal.h"

int main() {
  FootPosition stand = legForward({STAND_ANGLE[0], STAND_ANGLE[1], STAND_ANGLE[2]});
  float footForward = stand.forward;
  BodyPose poses[] = {{0, 0, -stand.up, 0, 0, 0}, {10, -5, 130, 5, -8, 3}};
  Stride strides[] = {{40, 0, 0}, {30, 10, 5}, {-60, 0, 0}, {0, 0, -15}};
  float phases[] = {0.0f, 0.3f, 0.8f, 0.95f};
  for (const BodyPose &pose : poses)
    for (const Stride &stride : strides)
      for (float phase : phases)
        for (int leg = 0; leg < LEG_COUNT; leg++) {
          Vector3 foot = groundFoot(leg, footForward);
          Vector3 offset = footOffset(leg, phase, stride, footForward, 20, 2);
          foot = {foot.forward + offset.forward, foot.left + offset.left, foot.up + offset.up};
          FootPosition inLeg = footInLegFrame(leg, pose, foot);
          LegAngles a = {0, 0, 0};
          bool reached = legInverse(inLeg, a);
          float angles[3] = {a.hip, a.femur, a.knee};
          printf("%f %f %f %d", inLeg.forward, inLeg.outward, inLeg.up, reached);
          for (int i = 0; i < 3; i++)
            printf(" %f %f", angles[i], angleToTicks(DEFAULT_CAL[leg * 3 + i], leg * 3 + i, angles[i]));
          printf("\n");
        }
}
"""

PREFERENCES_STAND_IN = """
#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
struct Preferences {
  bool begin(const char *, bool) { return false; }
  void end() {}
  uint32_t getUInt(const char *, uint32_t fallback) { return fallback; }
  size_t getBytesLength(const char *) { return 0; }
  size_t getBytes(const char *, void *, size_t) { return 0; }
  size_t putBytes(const char *, const void *, size_t) { return 0; }
  size_t putUInt(const char *, uint32_t) { return 0; }
};
"""


def python_rows():
    """The same cases as CPP_PROGRAM, through the Python port."""
    robot = rf.RobotFirmware()
    rows = []
    for pose in POSES:
        pose = pose or robot.stand_pose()
        for stride in STRIDES:
            for phase in PHASES:
                for leg in range(rf.LEG_COUNT):
                    foot = rf.ground_foot(leg, robot.foot_forward)
                    offset = rf.foot_offset(leg, phase, stride, robot.foot_forward, STEP_HEIGHT, STEP_DEPTH)
                    foot = rf.Vector3(foot.forward + offset.forward, foot.left + offset.left, foot.up + offset.up)
                    in_leg = rf.foot_in_leg_frame(leg, pose, foot)
                    angles = rf.leg_inverse(in_leg)
                    row = [in_leg.forward, in_leg.outward, in_leg.up, angles is not None]
                    for i, angle in enumerate((angles.hip, angles.femur, angles.knee) if angles else (0, 0, 0)):
                        row += [angle, rf.angle_to_ticks(robot.cal[leg * 3 + i], leg * 3 + i, angle)]
                    rows.append(row)
    return np.array(rows, dtype=float)


@pytest.mark.skipif(shutil.which("g++") is None, reason="needs g++ to build the firmware's headers")
def test_matches_the_cpp(tmp_path):
    (tmp_path / "Preferences.h").write_text(PREFERENCES_STAND_IN)
    (tmp_path / "check.cpp").write_text(CPP_PROGRAM)
    program = tmp_path / "check"
    subprocess.run(["g++", "-std=c++17", "-I", str(tmp_path), "-I", str(rf.FIRMWARE_DIR / "include"), "-o",
                    str(program), str(tmp_path / "check.cpp")], check=True)
    output = subprocess.run([str(program)], check=True, capture_output=True, text=True).stdout
    cpp = np.array([line.split() for line in output.splitlines()], dtype=float)
    python = python_rows()
    assert cpp.shape == python.shape
    assert python[:, 3].all(), "every case should be within the legs' reach"
    # The firmware works in float (about 7 digits): within 0.01 mm, degree or tick.
    worst = np.abs(cpp - python).max()
    assert worst < 0.01, f"Python port differs from the C++ by {worst:.4f}"


def test_firmware_numbers_are_read():
    for name in ("COXA", "UPDATE_MS", "PWM_MIN", "PWM_MAX", "MAX_STRIDE_MM", "STRIDE_CHANGE_MM_S",
                 "START_STEP_HEIGHT_MM", "MIN_STEP_RATE_HZ", "MAX_STEP_RATE_HZ", "STEP_DEPTH_MM"):
        assert isinstance(rf.FW[name], float), name
    assert len(rf.FW["SWING_ALONG"]) == len(rf.FW["SWING_UP"]) == 12
    assert len(rf.DEFAULT_CAL) == 12


def test_joint_angles_mean_the_same_in_mujoco():
    """The firmware's joint angles, set on the MuJoCo model, put each foot where the firmware
    meant it (body frame: MuJoCo +X = left, -Y = forward)."""
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)
    joint_qpos = [model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in JOINT_NAMES]
    robot = rf.RobotFirmware()
    pose = rf.BodyPose(5, -3, 140, 0, 0, 0)  # no tilt, so the leg frames line up with the body's
    feet = [rf.foot_in_leg_frame(leg, pose, rf.ground_foot(leg, robot.foot_forward)) for leg in range(rf.LEG_COUNT)]
    angles = [rf.leg_inverse(foot) for foot in feet]
    data.qpos[2] = 0.0  # base at the origin, so site positions are in the body frame
    data.qpos[joint_qpos] = joint_targets(angles)
    mujoco.mj_forward(model, data)
    for leg, name in enumerate(rf.LEG_NAMES):
        origin = rf.leg_origin(leg)
        forward = origin.forward + feet[leg].forward
        left = origin.left + rf.LEG_SIDE[leg] * feet[leg].outward
        expected = np.array([left, -forward, feet[leg].up]) / 1000
        site = data.site_xpos[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"foot_{name}")]
        assert np.allclose(site, expected, atol=1e-6), f"{name}: MuJoCo {site}, firmware {expected}"


def test_walks_forward():
    robot = FirmwareSim()
    assert "not " not in robot.command("w 60 0 0")
    robot.run(5.0)
    forward, left, _ = robot.position()
    assert not robot.fallen()
    assert forward > 150, f"walked only {forward:.0f} mm forward"
    assert abs(left) < 30, f"drifted {left:.0f} mm sideways"


def test_refuses_what_the_robot_refuses():
    robot = rf.RobotFirmware()
    assert "not walking" in robot.command("w 70 0 0")
    assert "not moving" in robot.command("t 0 25 0")
    assert "not changed" in robot.command("g 50 1")
    assert rf.is_still(robot.stride_target)

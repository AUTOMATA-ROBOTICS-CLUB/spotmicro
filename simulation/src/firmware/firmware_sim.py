"""The MuJoCo robot driven by the robot's own firmware code (src/firmware/robot_firmware.py).

Every 20 ms, as on the robot, the firmware takes one update and its joint angles become the
servos' targets; then the physics runs for those 20 ms. Commands are the serial monitor's.

Measurements use the firmware's directions: forward, left, up in mm, and roll + = right side
down, pitch + = nose up, yaw + = nose turned left, in degrees. The MuJoCo world is +X = left,
+Y = rear, +Z = up.
"""

import math

import mujoco
import numpy as np

from src.firmware import robot_firmware as rf
from src.sim.mj_runtime import LEG_NAMES as MUJOCO_LEG_NAMES
from src.sim.mj_runtime import SpotMicroSim

# The MuJoCo model's leg order (fr, fl, rr, rl) as firmware leg numbers (fl, fr, rl, rr).
FIRMWARE_LEG_FOR = [rf.LEG_NAMES.index(name) for name in MUJOCO_LEG_NAMES]


def joint_targets(angles: list[rf.LegAngles]) -> np.ndarray:
    """The firmware's joint angles (degrees, per leg in firmware order) as the MuJoCo model's 12
    actuator targets (radians). The angles mean the same in both (tests/test_robot_firmware.py)."""
    targets = []
    for leg in FIRMWARE_LEG_FOR:
        a = angles[leg]
        targets += [a.hip, a.femur, a.knee]
    return np.radians(targets)


class FirmwareSim:
    def __init__(self, sim: SpotMicroSim | None = None):
        self.sim = sim or SpotMicroSim()
        self.physics_steps = round(rf.UPDATE_S / self.sim.model.opt.timestep)
        force_range = self.sim.model.actuator_forcerange[self.sim.act_ids]
        self.max_torque = np.abs(force_range).max(axis=1)
        self.reset()

    def reset(self):
        """A fresh robot (firmware and body) standing at the origin."""
        self.robot = rf.RobotFirmware()
        base_height = (self.robot.stand_height + rf.FOOT_RADIUS_MM) / 1000
        self.sim.reset_to(base_height, joint_targets(self.robot.angles))
        self.start = self.sim.data.qpos[self.sim.base_qposadr : self.sim.base_qposadr + 3].copy()
        self.seconds = 0.0

    def command(self, line: str) -> str:
        return self.robot.command(line)

    def step(self) -> str | None:
        """One firmware update and 20 ms of physics. Returns what the robot printed, if anything."""
        message = self.robot.update()
        self.sim.set_joint_targets(joint_targets(self.robot.angles))
        self.sim.step_physics(self.physics_steps)
        self.seconds += rf.UPDATE_S
        return message

    def run(self, seconds: float):
        """Steps for `seconds`; returns what the robot printed."""
        messages = [self.step() for _ in range(round(seconds / rf.UPDATE_S))]
        return [m for m in messages if m]

    # --- measurements -------------------------------------------------------------------
    def position(self) -> tuple[float, float, float]:
        """How far the body has moved from where it started: forward, left (mm, in the starting
        directions) and its height above the floor (mm, at the hip axes)."""
        a = self.sim.base_qposadr
        x, y, z = self.sim.data.qpos[a : a + 3]
        return -(y - self.start[1]) * 1000, (x - self.start[0]) * 1000, z * 1000

    def tilt(self) -> tuple[float, float, float]:
        """The body's roll, pitch and yaw (degrees)."""
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, self.sim.base_quat())
        rotation = rotation.reshape(3, 3)
        forward_axis = rotation @ [0.0, -1.0, 0.0]
        left_axis = rotation @ [1.0, 0.0, 0.0]
        pitch = math.degrees(math.asin(np.clip(forward_axis[2], -1, 1)))  # nose up: forward points up
        roll = math.degrees(math.asin(np.clip(left_axis[2], -1, 1)))      # right side down: left side up
        yaw = math.degrees(math.atan2(forward_axis[0], -forward_axis[1]))  # nose towards +X (left)
        return roll, pitch, yaw

    def fallen(self) -> bool:
        roll, pitch, _ = self.tilt()
        return self.position()[2] < 0.5 * self.robot.rest_height or max(abs(roll), abs(pitch)) > 45

    def joint_lag(self) -> float:
        """The largest gap between where a servo is told to be and where it is (degrees)."""
        actual = self.sim.data.qpos[self.sim.qpos_adr]
        target = self.sim.data.ctrl[self.sim.act_ids]
        return float(np.degrees(np.abs(target - actual).max()))

    def servos_at_full_torque(self) -> int:
        """How many servos are pushing as hard as they can (MG996R stall torque in the model)."""
        torque = np.abs(self.sim.data.actuator_force[self.sim.act_ids])
        return int((torque >= 0.99 * self.max_torque).sum())

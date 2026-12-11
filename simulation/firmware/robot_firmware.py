"""The robot's own firmware walking code (firmware/src/robot.cpp, steps 5-7), ported to Python.

The simulator's other gait (firmware_gait.py) is Leika's: it takes speeds in m/s and picks its
own stride and step rate. This one takes the same commands as the real robot's serial monitor
(`h`, `w 40 0 0`, `g 20 1`, ...) and turns them into the same joint angles, so a gait tried in
the simulator behaves the same on the robot.

Ported function by function, with the same names in snake_case:
  firmware/include/leg_kinematics.h    leg_inverse, leg_forward
  firmware/include/body_kinematics.h   BodyPose, leg_origin, ground_foot, foot_in_leg_frame
  firmware/include/gait.h              Stride, swing_curve, foot_stride, foot_offset
  firmware/include/servo_cal.h         angle_to_ticks
  firmware/src/robot.cpp               RobotFirmware: the commands and the update every 20 ms
Not ported: levelling (step 8) and the GY-87, WiFi, and the `o`, `l`, `i` and `i0` commands.

The numbers (leg sizes, limits, speeds, the calibration table, the swing curve) are read from
the firmware's files when this module loads, so a change there reaches the simulator without
copying it here. tests/test_robot_firmware.py checks the port against the C++.

Units and frames are the firmware's: millimetres and degrees. The ground frame is forward, left,
up; each leg frame is forward, outward, up (see the headers above). The firmware's joint angles
are the MuJoCo model's joint angles, in degrees instead of radians.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, replace
from pathlib import Path

# ---------------------------------------------------------------------------
# Numbers read from the firmware
# ---------------------------------------------------------------------------
FIRMWARE_DIR = Path(__file__).resolve().parents[2] / "firmware"
FIRMWARE_FILES = ("include/robot_config.h", "include/body_kinematics.h", "include/gait.h", "src/robot.cpp")


def _without_comments(text: str) -> str:
    return re.sub(r"//.*", "", text)


def read_firmware_numbers(paths) -> dict:
    """Every `constexpr` number in the files: `NAME = 1.5f` gives {"NAME": 1.5}, and an array
    `NAME[4] = {1, 2, 3, 4}` gives {"NAME": [1, 2, 3, 4]}. Ones worked out from other constants
    (`UPDATE_MS / 1000.0f`) are skipped."""
    numbers = {}
    number = r"-?\d+(?:\.\d*)?"
    for path in paths:
        text = _without_comments(Path(path).read_text())
        for name, values in re.findall(r"constexpr\s+[\w\s]+?\s(\w+)\[\w*\]\s*=\s*\{([^{}]*)\};", text):
            numbers[name] = [float(v) for v in re.findall(number, values)]
        for line in text.splitlines():
            if line.strip().startswith("constexpr") and "[" not in line:
                for name, value in re.findall(rf"(\w+)\s*=\s*({number})f?\s*[;,]", line):
                    numbers[name] = float(value)
    return numbers


@dataclass(frozen=True)
class ServoCal:
    channel: int
    center: float     # pulse (ticks) at the reference pose
    direction: int    # +1: a bigger angle needs a bigger pulse
    ticks_per_deg: float


def read_default_cal(path) -> list[ServoCal]:
    """DEFAULT_CAL from robot_config.h: {channel, centre, direction, ticks per degree} per joint."""
    text = _without_comments(Path(path).read_text())
    table = re.search(r"DEFAULT_CAL\[\w*\]\s*=\s*\{(.*?)\};", text, re.DOTALL).group(1)
    rows = re.findall(r"\{\s*(\d+),\s*(\d+),\s*(-?\d+),\s*([\d.]+)f?\s*\}", table)
    return [ServoCal(int(ch), float(c), int(d), float(t)) for ch, c, d, t in rows]


FW = read_firmware_numbers(FIRMWARE_DIR / f for f in FIRMWARE_FILES)
DEFAULT_CAL = read_default_cal(FIRMWARE_DIR / "include/robot_config.h")

COXA_MM = FW["COXA"] * 1000
COXA_OFFSET_MM = FW["COXA_OFFSET"] * 1000
FEMUR_MM = FW["FEMUR"] * 1000
TIBIA_MM = FW["TIBIA"] * 1000
FOOT_RADIUS_MM = FW["FOOT_RADIUS"] * 1000
BODY_L_MM = FW["BODY_L"] * 1000
BODY_W_MM = FW["BODY_W"] * 1000

UPDATE_S = FW["UPDATE_MS"] / 1000  # the firmware moves the servos every 20 ms

# Leg order is the firmware's (not the MuJoCo model's fr, fl, rr, rl).
LEG_NAMES = ("fl", "fr", "rl", "rr")
LEG_COUNT = 4
LEG_FRONT = FW["LEG_FRONT"]  # +1 front, -1 rear
LEG_SIDE = FW["LEG_SIDE"]    # +1 left, -1 right


# ---------------------------------------------------------------------------
# leg_kinematics.h: one leg, foot position <-> joint angles
# ---------------------------------------------------------------------------
@dataclass
class FootPosition:
    forward: float
    outward: float
    up: float


@dataclass
class LegAngles:
    hip: float    # 0 = leg straight down, + = foot swings outward
    femur: float  # 0 = upper leg vertical, + = forward
    knee: float   # 0 = leg straight, + = bent


def leg_inverse(foot: FootPosition) -> LegAngles | None:
    """Foot position -> joint angles, or None if the leg can't reach it."""
    # Hip, from the front view: the leg plane passes COXA from the hip axis.
    side = foot.outward + COXA_MM
    hip_to_foot_squared = side * side + foot.up * foot.up
    if hip_to_foot_squared <= COXA_MM * COXA_MM:
        return None
    leg_length = math.sqrt(hip_to_foot_squared - COXA_MM * COXA_MM)
    hip = math.atan2(side, -foot.up) - math.atan2(COXA_MM, leg_length)

    # Femur and knee, from the side view in the leg plane.
    down = leg_length - COXA_OFFSET_MM
    reach = math.hypot(foot.forward, down)
    if reach > FEMUR_MM + TIBIA_MM or reach < abs(FEMUR_MM - TIBIA_MM):
        return None
    cos_knee = (reach * reach - FEMUR_MM * FEMUR_MM - TIBIA_MM * TIBIA_MM) / (2 * FEMUR_MM * TIBIA_MM)
    knee = math.acos(min(1.0, max(-1.0, cos_knee)))
    knee_offset = math.atan2(TIBIA_MM * math.sin(knee), FEMUR_MM + TIBIA_MM * math.cos(knee))
    femur = math.atan2(foot.forward, down) - knee_offset
    return LegAngles(math.degrees(hip), math.degrees(femur), math.degrees(knee))


def leg_forward(angles: LegAngles) -> FootPosition:
    """Joint angles -> foot position (the reverse of leg_inverse)."""
    hip, femur, knee = (math.radians(a) for a in (angles.hip, angles.femur, angles.knee))
    down = COXA_OFFSET_MM + FEMUR_MM * math.cos(femur) + TIBIA_MM * math.cos(femur + knee)
    forward = FEMUR_MM * math.sin(femur) + TIBIA_MM * math.sin(femur + knee)
    side = COXA_MM * math.cos(hip) + down * math.sin(hip)
    up = COXA_MM * math.sin(hip) - down * math.cos(hip)
    return FootPosition(forward, side - COXA_MM, up)


# ---------------------------------------------------------------------------
# body_kinematics.h: the body's pose with the feet planted
# ---------------------------------------------------------------------------
@dataclass
class BodyPose:
    forward: float = 0.0  # mm, body shifted towards its front
    left: float = 0.0     # mm, body shifted towards its left
    height: float = 0.0   # mm, hip axes above the foot centres
    roll: float = 0.0     # degrees, + = right side down
    pitch: float = 0.0    # degrees, + = nose up
    yaw: float = 0.0      # degrees, + = nose turns left


@dataclass
class Vector3:
    forward: float
    left: float
    up: float


def leg_origin(leg: int) -> Vector3:
    """A leg frame's origin in the body frame: on the femur axis, COXA out from the hip axis."""
    return Vector3(LEG_FRONT[leg] * BODY_L_MM / 2, LEG_SIDE[leg] * (BODY_W_MM / 2 + COXA_MM), 0.0)


def ground_foot(leg: int, foot_forward: float) -> Vector3:
    """Where a foot stands on the ground: under its leg origin, foot_forward in front of it."""
    origin = leg_origin(leg)
    return Vector3(origin.forward + foot_forward, origin.left, 0.0)


def ground_to_body(v: Vector3, pose: BodyPose) -> Vector3:
    """A ground-frame direction in the body frame: undoes the yaw, then the pitch, then the roll."""
    yaw = math.radians(pose.yaw)
    pitch_turn = -math.radians(pose.pitch)  # nose up is a negative turn about the left axis
    roll = math.radians(pose.roll)
    forward1 = math.cos(yaw) * v.forward + math.sin(yaw) * v.left
    left1 = -math.sin(yaw) * v.forward + math.cos(yaw) * v.left
    up1 = v.up
    forward2 = math.cos(pitch_turn) * forward1 - math.sin(pitch_turn) * up1
    up2 = math.sin(pitch_turn) * forward1 + math.cos(pitch_turn) * up1
    left3 = math.cos(roll) * left1 + math.sin(roll) * up2
    up3 = -math.sin(roll) * left1 + math.cos(roll) * up2
    return Vector3(forward2, left3, up3)


def foot_in_leg_frame(leg: int, pose: BodyPose, foot: Vector3) -> FootPosition:
    """The leg-frame position of a foot standing at `foot` (ground frame) with the body in `pose`."""
    body_to_foot = Vector3(foot.forward - pose.forward, foot.left - pose.left, foot.up - pose.height)
    in_body = ground_to_body(body_to_foot, pose)
    origin = leg_origin(leg)
    return FootPosition(in_body.forward - origin.forward, LEG_SIDE[leg] * (in_body.left - origin.left),
                        in_body.up - origin.up)


# ---------------------------------------------------------------------------
# gait.h: the trot
# ---------------------------------------------------------------------------
@dataclass
class Stride:
    forward: float = 0.0  # mm per step cycle
    left: float = 0.0     # mm per step cycle
    turn: float = 0.0     # degrees per step cycle, + = nose turns left


STANCE_FRACTION = FW["STANCE_FRACTION"]
LEG_PHASE_OFFSET = FW["LEG_PHASE_OFFSET"]
SWING_ALONG = FW["SWING_ALONG"]
SWING_UP = FW["SWING_UP"]


def swing_curve(points, t: float) -> float:
    """The Bezier curve through `points` at t (0..1)."""
    degree = len(points) - 1
    return sum(math.comb(degree, i) * t ** i * (1 - t) ** (degree - i) * p for i, p in enumerate(points))


def leg_phase(leg: int, phase: float) -> float:
    return math.fmod(phase + LEG_PHASE_OFFSET[leg], 1.0)


def all_feet_down(phase: float) -> bool:
    return all(leg_phase(leg, phase) <= STANCE_FRACTION for leg in range(LEG_COUNT))


def foot_stride(leg: int, stride: Stride, foot_forward: float) -> Vector3:
    """One foot's stride: the body's, plus the chord of the arc it travels round the body centre
    for the turn (2 sin(turn / 2) times its distance from the centre, at right angles to it)."""
    foot = ground_foot(leg, foot_forward)
    chord = 2 * math.sin(math.radians(stride.turn) / 2)
    return Vector3(stride.forward - chord * foot.left, stride.left + chord * foot.forward, 0.0)


def foot_offset(leg: int, phase: float, stride: Stride, foot_forward: float, step_height: float,
                step_depth: float) -> Vector3:
    """How far a foot is from where it stands (ground frame) at `phase` of the step cycle."""
    stride_vector = foot_stride(leg, stride, foot_forward)
    leg_cycle = leg_phase(leg, phase)
    if leg_cycle <= STANCE_FRACTION:
        # Stance: from half a stride ahead to half a stride behind, pressing down in the middle.
        t = leg_cycle / STANCE_FRACTION
        along = 0.5 - t
        striding = stride_vector.forward != 0 or stride_vector.left != 0
        up = -step_depth * math.sin(math.pi * t) if striding else 0.0
    else:
        # Swing: back from half a stride behind to half a stride ahead, lifting the foot.
        t = (leg_cycle - STANCE_FRACTION) / (1 - STANCE_FRACTION)
        along = 0.5 * swing_curve(SWING_ALONG, t)
        up = step_height * swing_curve(SWING_UP, t)
    return Vector3(along * stride_vector.forward, along * stride_vector.left, up)


# ---------------------------------------------------------------------------
# servo_cal.h: joint angle -> servo pulse
# ---------------------------------------------------------------------------
REF_ANGLE = FW["REF_ANGLE"]


def angle_to_ticks(cal: ServoCal, joint: int, degrees: float) -> float:
    return cal.center + cal.direction * cal.ticks_per_deg * (degrees - REF_ANGLE[joint % 3])


# ---------------------------------------------------------------------------
# robot.cpp: the commands and the update every UPDATE_S
# ---------------------------------------------------------------------------
class Unreachable(Exception):
    """A leg can't put its foot where the move or step needs it (robot.cpp's `why`)."""

    def __init__(self, leg: int, why: str):
        super().__init__(f"{LEG_NAMES[leg]} {why}")


def is_still(stride: Stride) -> bool:
    return stride.forward == 0 and stride.left == 0 and stride.turn == 0


def step_towards(value: float, target: float, max_step: float) -> float:
    return value + max(-max_step, min(max_step, target - value))


def along(a: BodyPose, b: BodyPose, t: float) -> BodyPose:
    """The pose a fraction t (0..1) of the way from a to b."""
    return BodyPose(*(x + (y - x) * t for x, y in zip(vars(a).values(), vars(b).values())))


def move_time(a: BodyPose, b: BodyPose) -> float:
    """How long a move takes: the shift at SHIFT_SPEED_MM_S or the largest turn at TURN_SPEED_DEG_S."""
    shift = math.sqrt((b.forward - a.forward) ** 2 + (b.left - a.left) ** 2 + (b.height - a.height) ** 2)
    turn = max(abs(b.roll - a.roll), abs(b.pitch - a.pitch), abs(b.yaw - a.yaw))
    return max(shift / FW["SHIFT_SPEED_MM_S"], turn / FW["TURN_SPEED_DEG_S"])


class RobotFirmware:
    """robot.cpp's state and commands. Unlike the real robot, it starts standing (as after `h`),
    since the simulator puts the robot down in the standing pose.

    command(line) runs one serial-monitor command and returns what the robot would print.
    update() is one UPDATE_S step; afterwards `angles` holds the joint angles sent to the servos
    (per leg, firmware order) and `pulses` their pulses."""

    def __init__(self, cal: list[ServoCal] = DEFAULT_CAL):
        self.cal = cal
        stand_foot = leg_forward(LegAngles(*FW["STAND_ANGLE"]))
        rest_foot = leg_forward(LegAngles(*FW["REST_ANGLE"]))
        self.foot_forward = stand_foot.forward
        self.stand_height = -stand_foot.up
        self.rest_height = -rest_foot.up

        self.pose = self.move_start = self.move_target = self.stand_pose()
        self.move_seconds = self.move_elapsed = 0.0
        self.stride_target = Stride()
        self.stride = Stride()
        self.phase = 0.0
        self.stepping = False
        self.step_height = FW["START_STEP_HEIGHT_MM"]
        self.step_rate = FW["START_STEP_RATE_HZ"]
        self.angles, self.pulses = self.feet_angles(self.pose, False, 0.0, self.stride)

    def stand_pose(self) -> BodyPose:
        return BodyPose(height=self.stand_height)

    def rest_pose(self) -> BodyPose:
        return BodyPose(height=self.rest_height)

    # --- feet -> joint angles and pulses ------------------------------------------------
    def feet_angles(self, body_pose: BodyPose, walking: bool, cycle_phase: float, gait_stride: Stride):
        """Joint angles and pulses for all four legs with the body in `body_pose` and the feet at
        the gait's `cycle_phase` (or planted). Raises Unreachable for the first leg that can't."""
        angles, pulses = [], []
        for leg in range(LEG_COUNT):
            foot = ground_foot(leg, self.foot_forward)
            if walking:
                offset = foot_offset(leg, cycle_phase, gait_stride, self.foot_forward, self.step_height,
                                     FW["STEP_DEPTH_MM"])
                foot = Vector3(foot.forward + offset.forward, foot.left + offset.left, foot.up + offset.up)
            leg_angles = leg_inverse(foot_in_leg_frame(leg, body_pose, foot))
            if leg_angles is None:
                raise Unreachable(leg, "can't reach its foot")
            leg_pulses = []
            for i, angle in enumerate((leg_angles.hip, leg_angles.femur, leg_angles.knee)):
                joint = leg * 3 + i
                ticks = round(angle_to_ticks(self.cal[joint], joint, angle))
                if ticks < FW["PWM_MIN"] or ticks > FW["PWM_MAX"]:
                    raise Unreachable(leg, "would go past a servo's safe range")
                leg_pulses.append(ticks)
            angles.append(leg_angles)
            pulses.append(leg_pulses)
        return angles, pulses

    def path_is_reachable(self, start: BodyPose, end: BodyPose, out: list) -> bool:
        """Every pose on the way, one per update, not just the end."""
        steps = int(max(1.0, math.ceil(move_time(start, end) / UPDATE_S)))
        for i in range(1, steps + 1):
            try:
                self.feet_angles(along(start, end, i / steps), False, 0.0, self.stride)
            except Unreachable as problem:
                out.append(f"not moving: on the way there, {problem}")
                return False
        return True

    def stride_is_reachable(self, body_pose: BodyPose, gait_stride: Stride, out: list) -> bool:
        """A whole step cycle at `gait_stride`."""
        for i in range(100):
            try:
                self.feet_angles(body_pose, True, i / 100, gait_stride)
            except Unreachable as problem:
                out.append(f"not walking: during the step, {problem}")
                return False
        return True

    # --- moves --------------------------------------------------------------------------
    def within_limits(self, target: BodyPose, out: list) -> bool:
        if target.height < self.rest_height - 0.5 or target.height > FW["MAX_HEIGHT_MM"]:
            out.append(f"not moving: height must be {self.rest_height:.0f}..{FW['MAX_HEIGHT_MM']:.0f} mm")
        elif abs(target.forward) > FW["MAX_SHIFT_MM"] or abs(target.left) > FW["MAX_SHIFT_MM"]:
            out.append(f"not moving: shift must be within +-{FW['MAX_SHIFT_MM']:.0f} mm")
        elif max(abs(target.roll), abs(target.pitch), abs(target.yaw)) > FW["MAX_TILT_DEG"]:
            out.append(f"not moving: tilt must be within +-{FW['MAX_TILT_DEG']:.0f} deg")
        else:
            return True
        return False

    def move_body(self, target: BodyPose, out: list) -> None:
        if not self.within_limits(target, out) or not self.path_is_reachable(self.pose, target, out):
            return
        self.move_start = self.pose
        self.move_target = target
        self.move_seconds = move_time(self.pose, target)
        self.move_elapsed = 0.0

    def walk(self, target: Stride, out: list) -> None:
        if (abs(target.forward) > FW["MAX_STRIDE_MM"] or abs(target.left) > FW["MAX_SIDE_STRIDE_MM"]
                or abs(target.turn) > FW["MAX_TURN_DEG"]):
            out.append(f"not walking: stride must be within +-{FW['MAX_STRIDE_MM']:.0f} mm forward, "
                       f"+-{FW['MAX_SIDE_STRIDE_MM']:.0f} mm sideways, +-{FW['MAX_TURN_DEG']:.0f} deg turn")
            return
        if self.stride_is_reachable(self.move_target, target, out):
            self.stride_target = target

    def nudge_stride(self, forward: float, left: float, turn: float) -> str:
        """Changes the stride by a small step (the Linux client's keys)."""
        out = []
        s = self.stride_target
        self.walk(Stride(s.forward + forward, s.left + left, s.turn + turn), out)
        self.print_body(out)
        return "\n".join(out)

    # --- every UPDATE_S -----------------------------------------------------------------
    def update_gait(self) -> bool:
        """Eases the stride towards the target and moves the step cycle on. True while stepping."""
        stride_step = FW["STRIDE_CHANGE_MM_S"] * UPDATE_S
        self.stride = Stride(step_towards(self.stride.forward, self.stride_target.forward, stride_step),
                             step_towards(self.stride.left, self.stride_target.left, stride_step),
                             step_towards(self.stride.turn, self.stride_target.turn,
                                          FW["TURN_CHANGE_DEG_S"] * UPDATE_S))
        wants_to_walk = not is_still(self.stride) or not is_still(self.stride_target)
        if not self.stepping and not wants_to_walk:
            return False
        self.stepping = True
        self.phase = math.fmod(self.phase + self.step_rate * UPDATE_S, 1.0)
        # Back to standing once the stride is zero and every foot is down.
        if not wants_to_walk and all_feet_down(self.phase):
            self.stepping = False
        return True

    def update(self) -> str | None:
        """One update: the body one step along its move, the feet one step along the gait.
        Returns what the robot prints, if anything."""
        body_moving = self.move_elapsed < self.move_seconds
        if body_moving:
            self.move_elapsed = min(self.move_seconds, self.move_elapsed + UPDATE_S)
            self.pose = along(self.move_start, self.move_target, self.move_elapsed / self.move_seconds)
        feet_moving = self.update_gait()
        if not body_moving and not feet_moving:
            return None
        try:
            self.angles, self.pulses = self.feet_angles(self.pose, self.stepping, self.phase, self.stride)
        except Unreachable as problem:
            # Skip this update and wind the stride down, which brings the feet back within reach.
            message = None if is_still(self.stride_target) else f"slowing to a stop: {problem}"
            self.stride_target = Stride()
            return message
        return None

    # --- commands -----------------------------------------------------------------------
    def command(self, line: str) -> str:
        """Runs one serial-monitor command; returns what the robot prints."""
        out = []
        if self.run_command(line, out):
            self.print_pose(out)
        return "\n".join(out)

    def run_command(self, line: str, out: list) -> bool:
        line = line.strip()
        if not line:
            return False
        command, args = line[0], line[1:].split()
        target = replace(self.move_target)

        def numbers(count, usage):
            try:
                values = [float(a) for a in args[:count]]
            except ValueError:
                values = []
            if len(values) < count:
                out.append(f"usage: {usage}")
                return None
            return values

        if line == "?":
            self.help(out)
            return False
        elif line == "h":
            self.stride_target = Stride()
            self.move_body(self.stand_pose(), out)
        elif line == "z":
            self.stride_target = Stride()
            self.move_body(self.rest_pose(), out)
        elif command == "b":
            if (values := numbers(1, "b <height mm>")) is None:
                return False
            target.height = values[0]
            self.move_body(target, out)
        elif command == "s":
            if (values := numbers(2, "s <forward> <left> (mm)")) is None:
                return False
            target.forward, target.left = values
            self.move_body(target, out)
        elif command == "t":
            if (values := numbers(3, "t <roll> <pitch> <yaw> (deg)")) is None:
                return False
            target.roll, target.pitch, target.yaw = values
            self.move_body(target, out)
        elif line == "c":
            self.move_body(BodyPose(height=target.height), out)
        elif command == "w":
            walk_stride = Stride()
            if args:
                if (values := numbers(3, "w <forward> <left> <turn> (mm, mm, deg per step), or w to stop")) is None:
                    return False
                walk_stride = Stride(*values)
            self.walk(walk_stride, out)
        elif command == "g":
            if (values := numbers(2, "g <step height mm> <steps per s>")) is None:
                return False
            height, rate = values
            if not (FW["MIN_STEP_HEIGHT_MM"] <= height <= FW["MAX_STEP_HEIGHT_MM"]
                    and FW["MIN_STEP_RATE_HZ"] <= rate <= FW["MAX_STEP_RATE_HZ"]):
                out.append(f"not changed: step height must be {FW['MIN_STEP_HEIGHT_MM']:.0f}.."
                           f"{FW['MAX_STEP_HEIGHT_MM']:.0f} mm, {FW['MIN_STEP_RATE_HZ']:.1f}.."
                           f"{FW['MAX_STEP_RATE_HZ']:.1f} steps per s")
                return False
            self.step_height, self.step_rate = height, rate
        elif line == "p":
            pass  # the caller prints the pose
        elif line in ("o", "l", "i", "i0"):
            out.append(f"'{line}' isn't in the simulator (servos stay on, no GY-87)")
            return False
        else:
            out.append("unknown command (? for help)")
            return False
        return True

    def print_body(self, out: list) -> None:
        p, s = self.move_target, self.stride_target
        out.append(f"  body: shift {p.forward:.0f} fwd {p.left:.0f} left mm | height {p.height:.0f} mm | "
                   f"roll {p.roll:.1f} pitch {p.pitch:.1f} yaw {p.yaw:.1f} deg")
        steps = f"steps {self.step_height:.0f} mm high, {self.step_rate:.1f} per s"
        if is_still(s):
            out.append(f"  gait: standing | {steps}")
        else:
            out.append(f"  gait: walking, stride {s.forward:.0f} fwd {s.left:.0f} left mm, "
                       f"turn {s.turn:.0f} deg | {steps}")

    def print_pose(self, out: list) -> None:
        self.print_body(out)
        out.append("  leg  foot: forward outward up      joint angles")
        for leg in range(LEG_COUNT):
            foot = foot_in_leg_frame(leg, self.move_target, ground_foot(leg, self.foot_forward))
            a = leg_inverse(foot)
            out.append(f"  {LEG_NAMES[leg]}  foot {foot.forward:6.1f} {foot.outward:6.1f} {foot.up:6.1f} mm   "
                       f"hip {a.hip:6.1f}  femur {a.femur:6.1f}  knee {a.knee:6.1f} deg")

    def help(self, out: list) -> None:
        out.append("h stand | z rest | b <mm> height | s <fwd> <left> shift (mm) | t <roll> <pitch> <yaw> tilt (deg)")
        out.append("c centre | w <fwd> <left> <turn> walk (mm, mm, deg per step; w alone stops) | g <mm> <per s> gait")
        out.append("p print | ? help")
        out.append(f"pitch + = nose up, roll + = right side down, yaw and turn + = nose left; "
                   f"standing height {self.stand_height:.0f} mm, rest {self.rest_height:.0f} mm")

// The robot program: steps 5 (stand), 6 (WiFi control), 7 (walk) and 8
// (levelling).
//
// Stand: all four legs hold the body in a pose - height, shift and tilt - with
// the feet planted where they stand (include/body_kinematics.h). The leg IK
// from step 4 turns each foot position into joint angles, and the calibration
// table from step 3 turns those into servo pulses. The body moves smoothly
// from one pose to the next, at SHIFT_SPEED_MM_S and TURN_SPEED_DEG_S.
//
// Walk: a trot (include/gait.h). Diagonal legs step together while the body
// keeps its pose. The stride eases towards the one asked for, so starting,
// stopping and changing direction are gradual; once the stride is back to
// zero the feet stop stepping at the next moment all four are down.
//
// Level: the GY-87 measures the body's tilt against gravity, and a slow
// correction is added to the body's roll and pitch until that matches the
// tilt asked for with 't' (level, unless you tilt it). On a slope the body
// stays level and the legs take up the difference. The tilt comes from the
// gyro and the accelerometer together (TiltFilter in imu.h), so the body
// rocking with the steps doesn't look like tilt; while walking the correction
// also moves more slowly. Off by default ('l').
// Needs the GY-87 zeroed: 'i0' here (standing on a flat floor) or in
// calibrate.
//
// Commands:
//   h                     stand (calibration's standing height, level)
//   z                     rest (body lowered)
//   b <mm>                body height: hip axes above the foot centres
//   s <fwd> <left>        shift the body over the feet (mm)
//   t <roll> <pitch> <yaw> tilt the body (degrees)
//                         pitch + = nose up, roll + = right side down,
//                         yaw + = nose turns left
//   c                     centre: no shift, no tilt, same height
//   w <fwd> <left> <turn> walk: stride per step cycle (mm, mm, degrees,
//                         turn + = left); "w" alone stops
//   g <mm> <per s>        gait: step height and step cycles per second
//   l                     levelling on / off
//   i                     tilt readout on / off (twice a second)
//   i0                    zero the GY-87: the robot is on a flat floor now
//   p                     print the pose, foot positions and joint angles
//   o                     outputs off (servos limp)
//   ?                     help
//
// h and z also stop walking.
//
// Example, on a table: "h" stands up, "t 0 10 0" lifts the nose 10 degrees,
// "c" goes back to neutral, "w 30 0 0" walks forward 30 mm per step, "w"
// stops and "z" lies down.
//
// Nothing moves until you send a command. The legs are switched on in the
// rest pose (close to how the robot lies when limp), one servo at a time, and
// then the body rises smoothly to the target.
//
// WiFi control: the robot runs the "RobotController" access point (wifi.h).
// Join it and either
//   - open http://192.168.4.1/ for buttons and sliders (robot_page.h), or
//   - run the Linux client (src/pc_controller.cpp) with the keyboard (keys
//     in onKey() below) or a gamepad (buttons in onKey(), sticks in
//     onStride()).
// They send the same commands as the serial monitor.

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <WebServer.h>
#include <Wire.h>

#include "body_kinematics.h"
#include "gait.h"
#include "imu.h"
#include "robot_config.h"
#include "servo_cal.h"

// ---- Settings ---------------------------------------------------------------

// How fast the body shifts and rises (mm/s) and turns (deg/s). A move takes as
// long as its slowest part needs, and every part arrives together.
constexpr float SHIFT_SPEED_MM_S = 40.0f;
constexpr float TURN_SPEED_DEG_S = 20.0f;
// How far the body may go. The legs reach a lot further, but past these the
// robot tips over (shift: the feet are about 200 mm apart each way) or the
// legs are nearly straight and the servos too weak (height).
constexpr float MAX_HEIGHT_MM = 190.0f;
constexpr float MAX_SHIFT_MM = 50.0f;
constexpr float MAX_TILT_DEG = 20.0f;

// Walking. Strides are per step cycle; the largest ones stay well inside the
// legs' reach (pc_test/gait_test.cpp checks a whole cycle at these).
constexpr float MAX_STRIDE_MM = 60.0f;      // forward or back
constexpr float MAX_SIDE_STRIDE_MM = 30.0f; // sideways
constexpr float MAX_TURN_DEG = 15.0f;
// How fast the stride may change, so a foot in stance never jumps.
constexpr float STRIDE_CHANGE_MM_S = 40.0f;
constexpr float TURN_CHANGE_DEG_S = 10.0f;
// Starting gait: 20 mm steps, one cycle per second (the simulator found the
// MG996Rs can't keep up with a 40 mm swing in a trot). Changed with 'g'.
constexpr float START_STEP_HEIGHT_MM = 20.0f;
constexpr float START_STEP_RATE_HZ = 1.0f;
constexpr float MIN_STEP_HEIGHT_MM = 5.0f, MAX_STEP_HEIGHT_MM = 40.0f;
constexpr float MIN_STEP_RATE_HZ = 0.5f, MAX_STEP_RATE_HZ = 2.5f;
// How far a foot presses down in the middle of its stance (gait.h).
constexpr float STEP_DEPTH_MM = 2.0f;

// Levelling. Each second the correction moves by this many times the
// difference between the tilt asked for and the tilt measured, so it settles
// in about 1 / LEVEL_GAIN_PER_S seconds. Walking, it is slower, so what the
// filter leaves of the steps' rocking averages out over several steps.
constexpr float LEVEL_GAIN_PER_S = 1.5f;
constexpr float LEVEL_WALK_GAIN_PER_S = 0.3f;
// The largest correction (deg), roll and pitch each.
constexpr float MAX_LEVEL_DEG = 15.0f;
// How fast the correction goes back to none when levelling is switched off.
constexpr float LEVEL_RETURN_DEG_S = 10.0f;

// How often the servos are updated (one 50 Hz servo frame).
constexpr uint32_t UPDATE_MS = 20;
constexpr float UPDATE_S = UPDATE_MS / 1000.0f;
// How far one key press from the Linux client moves the body or changes the
// stride.
constexpr float KEY_SHIFT_MM = 5.0f;
constexpr float KEY_TILT_DEG = 2.0f;
constexpr float KEY_STRIDE_MM = 10.0f;
constexpr float KEY_TURN_DEG = 5.0f;
// The gamepad's stick stride is repeated every 100 ms while a stick is
// pushed; if nothing arrives for this long (WiFi lost, client closed), the
// robot stops walking.
constexpr uint32_t STICK_TIMEOUT_MS = 500;

// ---- State ------------------------------------------------------------------

Adafruit_PWMServoDriver pca(PCA9685_ADDR, Wire);
ServoCal cal[SERVO_COUNT];

// Servos switched on (and so the body pose known).
bool legsOn = false;
// The pose the body is in now, and the move it is part of: from moveStart to
// moveTarget over moveSeconds.
BodyPose pose, moveStart, moveTarget;
float moveSeconds = 0, moveElapsed = 0;

// Walking: the stride asked for, the stride in use now (easing towards it),
// and where the step cycle is (0..1). `stepping` is true while the feet step.
Stride strideTarget = {0, 0, 0}, stride = {0, 0, 0};
float phase = 0;
bool stepping = false;
float stepHeight = START_STEP_HEIGHT_MM, stepRate = START_STEP_RATE_HZ;

// How far in front of the femur axis the feet stand, and the body heights of
// the calibration's standing and rest poses (set in setup()).
float footForward, standHeight, restHeight;
uint32_t lastUpdateMs = 0;

// Levelling: the GY-87 (found at startup, and its zero from calibrate 'i0'),
// whether levelling is on, and the correction added to the body's roll and
// pitch.
bool imuFound = false;
Tilt imuZero;
TiltFilter tiltFilter;
bool levelOn = false;
Tilt level = {0, 0};
// 'i' tilt readout running, and when it last printed.
bool showTilt = false;
uint32_t lastTiltMs = 0;
// The last stride from the gamepad's sticks, and when it arrived.
Stride stickStride = {0, 0, 0};
uint32_t lastStickMs = 0;

// ---- Body pose helpers ------------------------------------------------------

BodyPose standPose() { return {0, 0, standHeight, 0, 0, 0}; }
BodyPose restPose() { return {0, 0, restHeight, 0, 0, 0}; }

// The pose a fraction t (0..1) of the way from a to b.
BodyPose along(const BodyPose &a, const BodyPose &b, float t) {
  auto mix = [t](float from, float to) { return from + (to - from) * t; };
  return {mix(a.forward, b.forward), mix(a.left, b.left),
          mix(a.height, b.height),   mix(a.roll, b.roll),
          mix(a.pitch, b.pitch),     mix(a.yaw, b.yaw)};
}

// How long moving from a to b takes: the shift (straight-line mm) at
// SHIFT_SPEED_MM_S or the largest turn at TURN_SPEED_DEG_S, whichever is
// slower.
float moveTime(const BodyPose &a, const BodyPose &b) {
  float dForward = b.forward - a.forward, dLeft = b.left - a.left,
        dHeight = b.height - a.height;
  float shift = sqrtf(dForward * dForward + dLeft * dLeft + dHeight * dHeight);
  float turn = fmaxf(fabsf(b.roll - a.roll),
                     fmaxf(fabsf(b.pitch - a.pitch), fabsf(b.yaw - a.yaw)));
  return fmaxf(shift / SHIFT_SPEED_MM_S, turn / TURN_SPEED_DEG_S);
}

// `bodyPose` with the levelling correction added.
BodyPose levelled(const BodyPose &bodyPose) {
  BodyPose out = bodyPose;
  out.roll += level.roll;
  out.pitch += level.pitch;
  return out;
}

bool isStill(const Stride &s) {
  return s.forward == 0 && s.left == 0 && s.turn == 0;
}

// Moves `value` at most maxStep towards `target`.
float stepTowards(float value, float target, float maxStep) {
  return value + fmaxf(-maxStep, fminf(maxStep, target - value));
}

// ---- Feet -> servo pulses ---------------------------------------------------

// The pulses for a leg's three joints. Returns false if a joint would need a
// pulse outside PWM_MIN..PWM_MAX (past what the servo can do safely).
bool anglesToPulses(int leg, const LegAngles &angles, uint16_t pulses[3]) {
  const float jointAngles[3] = {angles.hip, angles.femur, angles.knee};
  for (int i = 0; i < 3; i++) {
    int joint = leg * 3 + i;
    long ticks = lroundf(angleToTicks(cal[joint], joint, jointAngles[i]));
    if (ticks < PWM_MIN || ticks > PWM_MAX)
      return false;
    pulses[i] = ticks;
  }
  return true;
}

// The pulses for all four legs with the body in `bodyPose` and the feet at
// the gait's `cyclePhase` of `gaitStride` (or planted, if `walking` is false).
// Returns the first leg that can't do it (and why), or -1 if all can.
int feetPulses(const BodyPose &bodyPose, bool walking, float cyclePhase,
               const Stride &gaitStride, uint16_t pulses[LEG_COUNT][3],
               const char **why = nullptr) {
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    Vector3 foot = groundFoot(leg, footForward);
    if (walking) {
      Vector3 offset = footOffset(leg, cyclePhase, gaitStride, footForward,
                                  stepHeight, STEP_DEPTH_MM);
      foot = {foot.forward + offset.forward, foot.left + offset.left,
              foot.up + offset.up};
    }
    LegAngles angles;
    const char *problem = nullptr;
    if (!legInverse(footInLegFrame(leg, bodyPose, foot), angles))
      problem = "can't reach its foot";
    else if (!anglesToPulses(leg, angles, pulses[leg]))
      problem = "would go past a servo's safe range";
    if (problem) {
      if (why)
        *why = problem;
      return leg;
    }
  }
  return -1;
}

// The pulses for all four legs with the feet planted.
int posePulses(const BodyPose &bodyPose, uint16_t pulses[LEG_COUNT][3],
               const char **why = nullptr) {
  return feetPulses(bodyPose, false, 0, stride, pulses, why);
}

// Checks every pose the body passes through on its way from `from` to `to`,
// one per servo update, not just the end: a leg could run out of reach on the
// way. Prints the problem to `out` and returns false if there is one.
bool pathIsReachable(const BodyPose &from, const BodyPose &to, Print &out) {
  int steps = int(fmaxf(1.0f, ceilf(moveTime(from, to) / UPDATE_S)));
  for (int i = 1; i <= steps; i++) {
    uint16_t pulses[LEG_COUNT][3];
    const char *why;
    int leg = posePulses(along(from, to, float(i) / steps), pulses, &why);
    if (leg >= 0) {
      out.printf("not moving: on the way there, %s %s\n", LEG_NAMES[leg], why);
      return false;
    }
  }
  return true;
}

// Checks a whole step cycle at `gaitStride` with the body in `bodyPose`.
// Prints the problem to `out` and returns false if there is one.
bool strideIsReachable(const BodyPose &bodyPose, const Stride &gaitStride,
                       Print &out) {
  for (int i = 0; i < 100; i++) {
    uint16_t pulses[LEG_COUNT][3];
    const char *why;
    int leg = feetPulses(bodyPose, true, i / 100.0f, gaitStride, pulses, &why);
    if (leg >= 0) {
      out.printf("not walking: during the step, %s %s\n", LEG_NAMES[leg], why);
      return false;
    }
  }
  return true;
}

// ---- Driving the servos -----------------------------------------------------

// Sends every servo its pulse. When the legs are off, they are switched on
// one servo at a time, so 12 servos starting together don't trip the power
// supply.
void driveServos(const uint16_t pulses[LEG_COUNT][3]) {
  for (int leg = 0; leg < LEG_COUNT; leg++)
    for (int i = 0; i < 3; i++) {
      pca.setPWM(cal[leg * 3 + i].channel, 0, pulses[leg][i]);
      if (!legsOn)
        delay(40);
    }
  legsOn = true;
}

void stopWalking() {
  strideTarget = stride = {0, 0, 0};
  stepping = false;
}

void outputsOff() {
  for (int channel = 0; channel < PCA_CHANNELS; channel++)
    pca.setPWM(channel, 0, 4096); // full-off bit: no pulse
  legsOn = false;
  moveSeconds = moveElapsed = 0;
  stopWalking();
  level = {0, 0};
}

// Checks `target` against the limits above. Prints the problem to `out` and
// returns false if it is past one.
bool withinLimits(const BodyPose &target, Print &out) {
  if (target.height < restHeight - 0.5f || target.height > MAX_HEIGHT_MM)
    out.printf("not moving: height must be %.0f..%.0f mm\n", restHeight,
               MAX_HEIGHT_MM);
  else if (fabsf(target.forward) > MAX_SHIFT_MM ||
           fabsf(target.left) > MAX_SHIFT_MM)
    out.printf("not moving: shift must be within +-%.0f mm\n", MAX_SHIFT_MM);
  else if (fabsf(target.roll) > MAX_TILT_DEG ||
           fabsf(target.pitch) > MAX_TILT_DEG ||
           fabsf(target.yaw) > MAX_TILT_DEG)
    out.printf("not moving: tilt must be within +-%.0f deg\n", MAX_TILT_DEG);
  else
    return true;
  return false;
}

// Starts moving the body to `target`. When the legs are off, they are switched
// on in the rest pose first. Problems are printed to `out`.
void moveBody(const BodyPose &target, Print &out) {
  if (!withinLimits(target, out))
    return;
  BodyPose from = legsOn ? pose : restPose();
  uint16_t pulses[LEG_COUNT][3];
  const char *why;
  int leg = posePulses(from, pulses, &why);
  if (leg >= 0)
    return (void)out.printf("can't switch on in the rest pose: %s %s\n",
                            LEG_NAMES[leg], why);
  if (!pathIsReachable(from, target, out))
    return;
  if (!legsOn) {
    driveServos(pulses);
    pose = from;
  }
  moveStart = from;
  moveTarget = target;
  moveSeconds = moveTime(from, target);
  moveElapsed = 0;
}

// Starts walking with `target` stride, or stops with a zero one. Problems are
// printed to `out`.
void walk(const Stride &target, Print &out) {
  if (fabsf(target.forward) > MAX_STRIDE_MM ||
      fabsf(target.left) > MAX_SIDE_STRIDE_MM ||
      fabsf(target.turn) > MAX_TURN_DEG)
    return (void)out.printf("not walking: stride must be within +-%.0f mm "
                            "forward, +-%.0f mm sideways, +-%.0f deg turn\n",
                            MAX_STRIDE_MM, MAX_SIDE_STRIDE_MM, MAX_TURN_DEG);
  if (!strideIsReachable(moveTarget, target, out))
    return;
  strideTarget = target;
}

// Every UPDATE_MS: eases the stride towards strideTarget and moves the step
// cycle on. Returns true if the feet are stepping.
bool updateGait() {
  stride.forward = stepTowards(stride.forward, strideTarget.forward,
                               STRIDE_CHANGE_MM_S * UPDATE_S);
  stride.left = stepTowards(stride.left, strideTarget.left,
                            STRIDE_CHANGE_MM_S * UPDATE_S);
  stride.turn =
      stepTowards(stride.turn, strideTarget.turn, TURN_CHANGE_DEG_S * UPDATE_S);
  bool wantsToWalk = !isStill(stride) || !isStill(strideTarget);
  if (!stepping && !wantsToWalk)
    return false;
  stepping = true;
  phase = fmodf(phase + stepRate * UPDATE_S, 1.0f);
  // Back to standing once the stride is zero and every foot is down.
  if (!wantsToWalk && allFeetDown(phase))
    stepping = false;
  return true;
}

// The body's tilt against gravity now, from the gyro and accelerometer
// together.
Tilt bodyTilt() { return lessZero(tiltFilter.tilt, imuZero); }

// Every UPDATE_MS: moves the levelling correction. On, it turns the body
// towards the tilt asked for (`pose`'s roll and pitch) as measured against
// gravity; off, it eases back to none. Returns true while there is a
// correction, so the servos must follow it.
//
// The body's tilt against gravity is the tilt asked for, plus the
// correction, plus the slope of the ground. The correction moves by a
// fraction of (asked for - measured) each update, so it stops moving where it
// cancels the slope.
bool updateLevel() {
  if (!levelOn) {
    float maxStep = LEVEL_RETURN_DEG_S * UPDATE_S;
    level.roll = stepTowards(level.roll, 0, maxStep);
    level.pitch = stepTowards(level.pitch, 0, maxStep);
    return level.roll != 0 || level.pitch != 0;
  }
  // Walking with the accelerometer alone ran to the limit within 1.5 s
  // (2026-12-08): it felt the rocking as tilt, and correcting that rocked the
  // body more. Hence the filtered tilt, and the slower gain while walking.
  Tilt measured = bodyTilt();
  float gain = stepping ? LEVEL_WALK_GAIN_PER_S : LEVEL_GAIN_PER_S;
  float fraction = gain * UPDATE_S;
  auto limit = [](float deg) {
    return fmaxf(-MAX_LEVEL_DEG, fminf(MAX_LEVEL_DEG, deg));
  };
  level.roll = limit(level.roll + fraction * (pose.roll - measured.roll));
  level.pitch = limit(level.pitch + fraction * (pose.pitch - measured.pitch));
  return true;
}

// Every UPDATE_MS: the body takes one step along its move, the feet one step
// along the gait, the levelling correction one step, and the servos follow.
void updateRobot() {
  if (!legsOn)
    return;
  bool bodyMoving = moveElapsed < moveSeconds;
  if (bodyMoving) {
    moveElapsed = fminf(moveSeconds, moveElapsed + UPDATE_S);
    pose = along(moveStart, moveTarget, moveElapsed / moveSeconds);
  }
  bool feetMoving = updateGait();
  Tilt previousLevel = level;
  bool levelling = updateLevel();
  if (!bodyMoving && !feetMoving && !levelling)
    return;
  uint16_t pulses[LEG_COUNT][3];
  const char *why;
  int leg = feetPulses(levelled(pose), stepping, phase, stride, pulses, &why);
  // A correction that takes a foot out of reach: keep the last one instead.
  if (leg >= 0 && levelling) {
    level = previousLevel;
    leg = feetPulses(levelled(pose), stepping, phase, stride, pulses, &why);
  }
  if (leg >= 0) {
    // Skip this update and wind the stride down, which brings the feet back
    // within reach.
    if (!isStill(strideTarget))
      Serial.printf("slowing to a stop: %s %s\n", LEG_NAMES[leg], why);
    strideTarget = {0, 0, 0};
    return;
  }
  driveServos(pulses);
}

// ---- Commands ---------------------------------------------------------------
// The same commands come from the serial monitor, the web page and the Linux
// client's keys.

// The body pose the robot is heading for, and the gait, on two lines.
void printBody(Print &out) {
  if (!legsOn)
    return (void)out.println("  off");
  const BodyPose &p = moveTarget;
  out.printf("  body: shift %.0f fwd %.0f left mm | height %.0f mm | roll "
             "%.1f pitch %.1f yaw %.1f deg\n",
             p.forward, p.left, p.height, p.roll, p.pitch, p.yaw);
  if (isStill(strideTarget))
    out.printf("  gait: standing | steps %.0f mm high, %.1f per s\n",
               stepHeight, stepRate);
  else
    out.printf("  gait: walking, stride %.0f fwd %.0f left mm, turn %.0f deg "
               "| steps %.0f mm high, %.1f per s\n",
               strideTarget.forward, strideTarget.left, strideTarget.turn,
               stepHeight, stepRate);
  if (levelOn)
    out.printf("  level: on, correcting roll %.1f pitch %.1f deg\n", level.roll,
               level.pitch);
  else
    out.println("  level: off");
}

// The body pose and gait, then each leg's foot position and joint angles
// with the feet planted.
void printPose(Print &out) {
  printBody(out);
  if (!legsOn)
    return;
  out.println("  leg  foot: forward outward up      joint angles");
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    FootPosition foot = footForPose(leg, moveTarget, footForward);
    LegAngles angles;
    legInverse(foot, angles);
    out.printf("  %s  foot %6.1f %6.1f %6.1f mm   hip %6.1f  femur %6.1f  "
               "knee %6.1f deg\n",
               LEG_NAMES[leg], foot.forward, foot.outward, foot.up, angles.hip,
               angles.femur, angles.knee);
  }
}

void help(Print &out) {
  out.println("\nh stand | z rest | b <mm> height | s <fwd> <left> shift "
              "(mm) | t <roll> <pitch> <yaw> tilt (deg)");
  out.println("c centre | w <fwd> <left> <turn> walk (mm, mm, deg per step; "
              "w alone stops) | g <mm> <per s> gait");
  out.println("l level on/off | i tilt readout on/off | i0 zero the GY-87 "
              "(on a flat floor)");
  out.println("p print | o off | ? help");
  out.printf("pitch + = nose up, roll + = right side down, yaw and turn + = "
             "nose left; standing height %.0f mm, rest %.0f mm\n",
             standHeight, restHeight);
}

// 'i0': takes the GY-87's reading now as the robot's tilt against the floor,
// which must be flat. Standing, that is the tilt the body is held at (the one
// asked for plus any levelling correction); with the legs off, the body is
// taken to be level, as on calibrate's flat box. The robot is still, so the
// gyro's bias is measured again too.
void zeroImu(Print &out) {
  if (stepping)
    return (void)out.println("not zeroed: stop walking first");
  BodyPose body = legsOn ? levelled(pose) : BodyPose{0, 0, 0, 0, 0, 0};
  tiltFilter.gyroBias = measureGyroBias();
  Tilt raw = readRawTilt(200);
  tiltFilter.tilt = raw;
  imuZero = {raw.pitch - body.pitch, raw.roll - body.roll};
  saveImuZero(imuZero);
  out.printf("zeroed: the body is at pitch %.1f roll %.1f deg against the "
             "floor now (saved to flash)\n",
             body.pitch, body.roll);
}

// The 'i' readout: the body's tilt against gravity (and from the
// accelerometer alone, to compare), the tilt asked for, and the levelling
// correction.
void printTilt() {
  Tilt measured = bodyTilt();
  Tilt accelOnly = lessZero(tiltFilter.accelTilt, imuZero);
  Serial.printf("tilt: pitch %+.1f roll %+.1f deg (+ = nose up, right side "
                "down; accel only %+.1f %+.1f) | asked %+.1f %+.1f | "
                "correction %+.1f %+.1f (%s)\n",
                measured.pitch, measured.roll, accelOnly.pitch, accelOnly.roll,
                pose.pitch, pose.roll, level.pitch, level.roll,
                !levelOn   ? "off"
                : stepping ? "levelling, walking"
                           : "levelling");
}

// Runs one command. Problems and usage go to `out`. Returns true if the
// command ran, so the caller can show the new pose.
bool runCommand(String line, Print &out) {
  line.trim();
  if (line.isEmpty())
    return false;
  char command = line[0];
  String args = line.substring(1);
  args.trim();
  // These need the legs on.
  BodyPose target = moveTarget;
  bool needsLegsOn = command == 'b' || command == 's' || command == 't' ||
                     command == 'c' || command == 'w';
  if (needsLegsOn && !legsOn) {
    out.println("the legs are off - 'h' first");
    return false;
  }

  if (line == "?") {
    help(out);
    return false;
  } else if (line == "h") {
    strideTarget = {0, 0, 0};
    moveBody(standPose(), out);
  } else if (line == "z") {
    strideTarget = {0, 0, 0};
    moveBody(restPose(), out);
  } else if (command == 'b') {
    if (sscanf(args.c_str(), "%f", &target.height) != 1) {
      out.println("usage: b <height mm>");
      return false;
    }
    moveBody(target, out);
  } else if (command == 's') {
    if (sscanf(args.c_str(), "%f %f", &target.forward, &target.left) != 2) {
      out.println("usage: s <forward> <left> (mm)");
      return false;
    }
    moveBody(target, out);
  } else if (command == 't') {
    if (sscanf(args.c_str(), "%f %f %f", &target.roll, &target.pitch,
               &target.yaw) != 3) {
      out.println("usage: t <roll> <pitch> <yaw> (deg)");
      return false;
    }
    moveBody(target, out);
  } else if (line == "c") {
    moveBody({0, 0, target.height, 0, 0, 0}, out);
  } else if (command == 'w') {
    Stride walkStride = {0, 0, 0};
    if (!args.isEmpty() && sscanf(args.c_str(), "%f %f %f", &walkStride.forward,
                                  &walkStride.left, &walkStride.turn) != 3) {
      out.println("usage: w <forward> <left> <turn> (mm, mm, deg per step), "
                  "or w to stop");
      return false;
    }
    walk(walkStride, out);
  } else if (command == 'g') {
    float height, rate;
    if (sscanf(args.c_str(), "%f %f", &height, &rate) != 2) {
      out.println("usage: g <step height mm> <steps per s>");
      return false;
    }
    if (height < MIN_STEP_HEIGHT_MM || height > MAX_STEP_HEIGHT_MM ||
        rate < MIN_STEP_RATE_HZ || rate > MAX_STEP_RATE_HZ) {
      out.printf("not changed: step height must be %.0f..%.0f mm, %.1f..%.1f "
                 "steps per s\n",
                 MIN_STEP_HEIGHT_MM, MAX_STEP_HEIGHT_MM, MIN_STEP_RATE_HZ,
                 MAX_STEP_RATE_HZ);
      return false;
    }
    stepHeight = height;
    stepRate = rate;
  } else if (line == "l" || line == "i" || line == "i0") {
    if (!imuFound) {
      out.println("no GY-87 found at startup (run i2c_scan)");
      return false;
    }
    if (line == "l") {
      levelOn = !levelOn;
    } else if (line == "i") {
      showTilt = !showTilt;
      out.println(showTilt ? "tilt readout on ('i' to stop)"
                           : "tilt readout off");
      return false;
    } else {
      zeroImu(out);
      return false;
    }
  } else if (line == "p") {
    // Nothing to do: the caller shows the pose.
  } else if (line == "o") {
    outputsOff();
  } else {
    out.println("unknown command (? for help)");
    return false;
  }
  return true;
}

// A command typed in the serial monitor.
void handle(const String &line) {
  if (runCommand(line, Serial))
    printPose(Serial);
}

// Moves the body by a small step from where it is heading (Linux client
// keys).
void nudge(float forward, float left, float height, float roll, float pitch,
           float yaw) {
  if (!legsOn)
    return (void)Serial.println("the legs are off - 'h' first");
  BodyPose target = moveTarget;
  target.forward += forward;
  target.left += left;
  target.height += height;
  target.roll += roll;
  target.pitch += pitch;
  target.yaw += yaw;
  moveBody(target, Serial);
  printBody(Serial);
}

// Changes the stride by a small step (Linux client keys).
void nudgeStride(float forward, float left, float turn) {
  if (!legsOn)
    return (void)Serial.println("the legs are off - 'h' first");
  walk({strideTarget.forward + forward, strideTarget.left + left,
        strideTarget.turn + turn},
       Serial);
  printBody(Serial);
}

// ---- WiFi: Linux client keys ------------------------------------------------

// Linux evdev key codes from src/pc_controller.cpp (see wifi.h).
void onKey(int32_t code) {
  const float mm = KEY_SHIFT_MM, deg = KEY_TILT_DEG;
  const float strideMm = KEY_STRIDE_MM, turnDeg = KEY_TURN_DEG;
  switch (code) {
  // ---- Keyboard ----
  case 35: // H -> stand
    return handle("h");
  case 44: // Z -> rest
    return handle("z");
  case 46: // C -> centre
    return handle("c");
  case 24: // O -> outputs off
    return handle("o");
  case 25: // P -> print
    return handle("p");
  case 53: // / (the ? key) -> help
    return handle("?");
  case 103: // Up -> body forward
    return nudge(mm, 0, 0, 0, 0, 0);
  case 108: // Down -> body back
    return nudge(-mm, 0, 0, 0, 0, 0);
  case 105: // Left -> body left
    return nudge(0, mm, 0, 0, 0, 0);
  case 106: // Right -> body right
    return nudge(0, -mm, 0, 0, 0, 0);
  case 104: // Page Up -> higher
    return nudge(0, 0, mm, 0, 0, 0);
  case 109: // Page Down -> lower
    return nudge(0, 0, -mm, 0, 0, 0);
  case 17: // W -> nose up
    return nudge(0, 0, 0, 0, deg, 0);
  case 31: // S -> nose down
    return nudge(0, 0, 0, 0, -deg, 0);
  case 30: // A -> left side down
    return nudge(0, 0, 0, -deg, 0, 0);
  case 32: // D -> right side down
    return nudge(0, 0, 0, deg, 0, 0);
  case 16: // Q -> turn nose left
    return nudge(0, 0, 0, 0, 0, deg);
  case 18: // E -> turn nose right
    return nudge(0, 0, 0, 0, 0, -deg);
  case 23: // I -> walk faster forward
    return nudgeStride(strideMm, 0, 0);
  case 37: // K -> walk faster back
    return nudgeStride(-strideMm, 0, 0);
  case 36: // J -> walk more to the left
    return nudgeStride(0, strideMm, 0);
  case 38: // L -> walk more to the right
    return nudgeStride(0, -strideMm, 0);
  case 49: // N -> turn more to the left
    return nudgeStride(0, 0, turnDeg);
  case 50: // M -> turn more to the right
    return nudgeStride(0, 0, -turnDeg);
  case 57: // Space -> stop walking
    return handle("w");
  case 47: // V -> levelling on / off
    return handle("l");

  // ---- DualSense (the d-pad comes as the arrow keys) ----
  case 304: // Cross -> stand
    return handle("h");
  case 305: // Circle -> rest
    return handle("z");
  case 307: // Triangle -> centre
    return handle("c");
  case 308: // Square -> outputs off
    return handle("o");
  case 310: // L1 -> lower
    return nudge(0, 0, -mm, 0, 0, 0);
  case 311: // R1 -> higher
    return nudge(0, 0, mm, 0, 0, 0);
  case 312: // L2 -> nose down
    return nudge(0, 0, 0, 0, -deg, 0);
  case 313: // R2 -> nose up
    return nudge(0, 0, 0, 0, deg, 0);
  case 315: // Options -> levelling on / off
    return handle("l");
  case 316: // PS button -> stop walking
    return handle("w");
  default:
    Serial.printf("unmapped key %ld\n", (long)code);
  }
}

// ---- WiFi: Linux client gamepad sticks --------------------------------------

// A stride from the gamepad's sticks (see wifi.h). It is repeated every 100 ms
// while a stick is pushed, so only a change is acted on (and printed).
void onStride(float forward, float left, float turn) {
  Stride target = {forward, left, turn};
  lastStickMs = millis();
  if (target.forward == stickStride.forward &&
      target.left == stickStride.left && target.turn == stickStride.turn)
    return;
  stickStride = target;
  if (!legsOn)
    return (void)Serial.println("the legs are off - Cross to stand");
  walk(target, Serial);
}

// Every loop: stops walking if the sticks were pushed but their stride
// stopped arriving.
void checkStick() {
  if (isStill(stickStride) || millis() - lastStickMs < STICK_TIMEOUT_MS)
    return;
  stickStride = {0, 0, 0};
  if (!isStill(strideTarget)) {
    Serial.println("gamepad silent: stopping");
    strideTarget = {0, 0, 0};
  }
}

#include "wifi.h"

// ---- WiFi: web page ---------------------------------------------------------

#include "robot_page.h"

WebServer server(80);

// Collects printed text in a String, so a web request can send back what a
// command printed.
struct StringPrint : Print {
  String text;
  size_t write(uint8_t c) override {
    text += char(c);
    return 1;
  }
};

// `text` as a JSON string: in quotes, with quotes, backslashes and line
// breaks escaped.
String jsonString(const String &text) {
  String json = "\"";
  for (char ch : text) {
    if (ch == '"' || ch == '\\')
      json += '\\';
    if (ch == '\n')
      json += "\\n";
    else if (ch != '\r')
      json += ch;
  }
  return json + "\"";
}

// Replies with the pose the body is heading for, the stride and gait, the
// limits (for the sliders' ranges) and `message`.
void sendState(const String &message) {
  const BodyPose &p = moveTarget;
  char numbers[600];
  snprintf(numbers, sizeof(numbers),
           "{\"on\":%s,\"imu\":%s,\"level\":%s,\"height\":%.1f,\"forward\":%."
           "1f,\"left\":%.1f,"
           "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
           "\"walkForward\":%.1f,\"walkLeft\":%.1f,\"walkTurn\":%.1f,"
           "\"stepHeight\":%.1f,\"stepRate\":%.2f,\"limits\":{"
           "\"minHeight\":%.0f,\"maxHeight\":%.0f,\"shift\":%.0f,"
           "\"tilt\":%.0f,\"stride\":%.0f,\"sideStride\":%.0f,\"turn\":%.0f,"
           "\"minStepHeight\":%.0f,\"maxStepHeight\":%.0f,"
           "\"minStepRate\":%.1f,\"maxStepRate\":%.1f},\"message\":",
           legsOn ? "true" : "false", imuFound ? "true" : "false",
           levelOn ? "true" : "false", p.height, p.forward, p.left, p.roll,
           p.pitch, p.yaw, strideTarget.forward, strideTarget.left,
           strideTarget.turn, stepHeight, stepRate, ceilf(restHeight),
           MAX_HEIGHT_MM, MAX_SHIFT_MM, MAX_TILT_DEG, MAX_STRIDE_MM,
           MAX_SIDE_STRIDE_MM, MAX_TURN_DEG, MIN_STEP_HEIGHT_MM,
           MAX_STEP_HEIGHT_MM, MIN_STEP_RATE_HZ, MAX_STEP_RATE_HZ);
  String trimmed = message;
  trimmed.trim();
  server.send(200, "application/json",
              String(numbers) + jsonString(trimmed) + "}");
}

void webBegin() {
  server.on("/", [] { server.send(200, "text/html", ROBOT_PAGE); });
  // /cmd?c=<command>: runs a command, e.g. /cmd?c=b%20150.
  server.on("/cmd", [] {
    String command = server.arg("c");
    Serial.printf("web: %s\n", command.c_str());
    StringPrint messages;
    runCommand(command, messages);
    Serial.print(messages.text);
    sendState(messages.text);
  });
  server.begin();
  Serial.printf("web page on http://%s/\n", WiFi.softAPIP().toString().c_str());
}

// ---- Setup and loop ---------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin(SDA_PIN, SCL_PIN);
  if (!pca.begin())
    Serial.println("PCA9685 not responding - run the i2c_scan step first");
  pca.setOscillatorFrequency(PCA9685_OSC_HZ);
  pca.setPWMFreq(SERVO_FREQ_HZ);
  outputsOff();
  imuFound = imuBegin();
  imuZero = loadImuZero();
  // The robot lies still at power-up: measure the gyro's bias now.
  if (imuFound)
    tiltFilter.gyroBias = measureGyroBias();
  if (!imuFound)
    Serial.printf("GY-87 not found at 0x68 on SDA %d / SCL %d - no levelling "
                  "(run i2c_scan to find out why)\n",
                  IMU_SDA_PIN, IMU_SCL_PIN);

  bool saved = loadCal(cal);
  // The calibration's standing and rest poses, as body heights. The feet
  // stand where the standing pose puts them.
  FootPosition standFoot =
      legForward({STAND_ANGLE[0], STAND_ANGLE[1], STAND_ANGLE[2]});
  FootPosition restFoot =
      legForward({REST_ANGLE[0], REST_ANGLE[1], REST_ANGLE[2]});
  footForward = standFoot.forward;
  standHeight = -standFoot.up;
  restHeight = -restFoot.up;

  Serial.printf("\nrobot ready (%s) - servos are off until you send a "
                "command\n",
                saved ? "calibration from flash"
                      : "defaults from robot_config.h");
  help(Serial);

  udpBegin();
  webBegin();
}

void loop() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      handle(line);
      line = "";
    } else {
      line += ch;
    }
  }
  udpLoop();
  checkStick();
  server.handleClient();
  uint32_t sinceUpdateMs = millis() - lastUpdateMs;
  if (sinceUpdateMs >= UPDATE_MS) {
    lastUpdateMs = millis();
    // The tilt filter runs all the time, so it is ready when levelling is
    // switched on. It adds up the gyro over the real time since the last
    // update (capped, for the first one).
    if (imuFound)
      tiltFilter.update(fminf(sinceUpdateMs / 1000.0f, 0.1f));
    updateRobot();
  }
  if (showTilt && millis() - lastTiltMs >= 500) {
    lastTiltMs = millis();
    printTilt();
  }
}

// Step 5: stand. All four legs hold the body in a pose - height, shift and
// tilt - with the feet planted where they stand (include/body_kinematics.h).
// The leg IK from step 4 turns each foot position into joint angles, and the
// calibration table from step 3 turns those into servo pulses. The body moves
// smoothly from one pose to the next, at SHIFT_SPEED_MM_S and TURN_SPEED_DEG_S.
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
//   p                     print the pose, foot positions and joint angles
//   o                     outputs off (servos limp)
//   ?                     help
//
// Example, on a table: "h" stands up, "t 0 10 0" lifts the nose 10 degrees,
// "s 20 0" moves the body 20 mm forward over the feet, "c" goes back to
// neutral and "z" lies down.
//
// Nothing moves until you send a command. The legs are switched on in the
// rest pose (close to how the robot lies when limp), one servo at a time, and
// then the body rises smoothly to the target.

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Wire.h>

#include "body_kinematics.h"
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
// How often the servos are updated (one 50 Hz servo frame).
constexpr uint32_t UPDATE_MS = 20;

// ---- State ------------------------------------------------------------------

Adafruit_PWMServoDriver pca(PCA9685_ADDR, Wire);
ServoCal cal[SERVO_COUNT];

// Servos switched on (and so the body pose known).
bool legsOn = false;
// The pose the servos are holding now, and the move it is part of: from
// moveStart to moveTarget over moveSeconds.
BodyPose pose, moveStart, moveTarget;
float moveSeconds = 0, moveElapsed = 0;

// How far in front of the femur axis the feet stand, and the body heights of
// the calibration's standing and rest poses (set in setup()).
float footForward, standHeight, restHeight;
uint32_t lastUpdateMs = 0;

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

// ---- Body pose -> servo pulses ----------------------------------------------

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

// The pulses for all four legs in `bodyPose`. Returns the first leg that can't
// do it (and why), or -1 if all can.
int posePulses(const BodyPose &bodyPose, uint16_t pulses[LEG_COUNT][3],
               const char **why = nullptr) {
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    LegAngles angles;
    const char *problem = nullptr;
    if (!legInverse(footForPose(leg, bodyPose, footForward), angles))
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

// Checks every pose the body passes through on its way from `from` to `to`,
// one per servo update, not just the end: a leg could run out of reach on the
// way. Prints the problem and returns false if there is one.
bool pathIsReachable(const BodyPose &from, const BodyPose &to) {
  int steps = int(fmaxf(1.0f, ceilf(moveTime(from, to) * 1000 / UPDATE_MS)));
  for (int i = 1; i <= steps; i++) {
    uint16_t pulses[LEG_COUNT][3];
    const char *why;
    int leg = posePulses(along(from, to, float(i) / steps), pulses, &why);
    if (leg >= 0) {
      Serial.printf("not moving: on the way there, %s %s\n", LEG_NAMES[leg],
                    why);
      return false;
    }
  }
  return true;
}

// ---- Driving the servos -----------------------------------------------------

// Sends every servo its pulse for `bodyPose` (already checked).
void drivePose(const BodyPose &bodyPose) {
  uint16_t pulses[LEG_COUNT][3];
  if (posePulses(bodyPose, pulses) >= 0)
    return;
  for (int leg = 0; leg < LEG_COUNT; leg++)
    for (int i = 0; i < 3; i++) {
      pca.setPWM(cal[leg * 3 + i].channel, 0, pulses[leg][i]);
      // Switching on: one servo at a time, so 12 servos starting together
      // don't trip the power supply.
      if (!legsOn)
        delay(40);
    }
  pose = bodyPose;
  legsOn = true;
}

void outputsOff() {
  for (int channel = 0; channel < PCA_CHANNELS; channel++)
    pca.setPWM(channel, 0, 4096); // full-off bit: no pulse
  legsOn = false;
  moveSeconds = moveElapsed = 0;
}

// Checks `target` against the limits above. Prints the problem and returns
// false if it is past one.
bool withinLimits(const BodyPose &target) {
  if (target.height < restHeight - 0.5f || target.height > MAX_HEIGHT_MM)
    Serial.printf("not moving: height must be %.0f..%.0f mm\n", restHeight,
                  MAX_HEIGHT_MM);
  else if (fabsf(target.forward) > MAX_SHIFT_MM ||
           fabsf(target.left) > MAX_SHIFT_MM)
    Serial.printf("not moving: shift must be within +-%.0f mm\n", MAX_SHIFT_MM);
  else if (fabsf(target.roll) > MAX_TILT_DEG ||
           fabsf(target.pitch) > MAX_TILT_DEG ||
           fabsf(target.yaw) > MAX_TILT_DEG)
    Serial.printf("not moving: tilt must be within +-%.0f deg\n", MAX_TILT_DEG);
  else
    return true;
  return false;
}

// Starts moving the body to `target`. When the legs are off, they are switched
// on in the rest pose first.
void moveBody(const BodyPose &target) {
  if (!withinLimits(target))
    return;
  BodyPose from = legsOn ? pose : restPose();
  uint16_t pulses[LEG_COUNT][3];
  const char *why;
  int leg = posePulses(from, pulses, &why);
  if (leg >= 0)
    return (void)Serial.printf("can't switch on in the rest pose: %s %s\n",
                               LEG_NAMES[leg], why);
  if (!pathIsReachable(from, target))
    return;
  if (!legsOn)
    drivePose(from);
  moveStart = from;
  moveTarget = target;
  moveSeconds = moveTime(from, target);
  moveElapsed = 0;
}

// Every UPDATE_MS: the body takes one step along its move.
void updateBody() {
  if (!legsOn || moveElapsed >= moveSeconds)
    return;
  moveElapsed = fminf(moveSeconds, moveElapsed + UPDATE_MS / 1000.0f);
  drivePose(along(moveStart, moveTarget, moveElapsed / moveSeconds));
}

// ---- Serial commands --------------------------------------------------------

void printPose() {
  if (!legsOn)
    return (void)Serial.println("  off");
  const BodyPose &p = moveTarget;
  Serial.printf("  body: shift %.0f fwd %.0f left mm | height %.0f mm | roll "
                "%.1f pitch %.1f yaw %.1f deg\n",
                p.forward, p.left, p.height, p.roll, p.pitch, p.yaw);
  Serial.println("  leg  foot: forward outward up      joint angles");
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    FootPosition foot = footForPose(leg, p, footForward);
    LegAngles angles;
    legInverse(foot, angles);
    Serial.printf("  %s  foot %6.1f %6.1f %6.1f mm   hip %6.1f  femur %6.1f  "
                  "knee %6.1f deg\n",
                  LEG_NAMES[leg], foot.forward, foot.outward, foot.up,
                  angles.hip, angles.femur, angles.knee);
  }
}

void help() {
  Serial.println("\nh stand | z rest | b <mm> height | s <fwd> <left> shift "
                 "(mm) | t <roll> <pitch> <yaw> tilt (deg)");
  Serial.println("c centre | p print | o off | ? help");
  Serial.printf("pitch + = nose up, roll + = right side down, yaw + = nose "
                "left; standing height %.0f mm, rest %.0f mm\n",
                standHeight, restHeight);
}

void handle(String line) {
  line.trim();
  if (line.isEmpty())
    return;
  char command = line[0];
  String args = line.substring(1);
  args.trim();
  // b, s, t and c change the pose the body is heading for.
  BodyPose target = moveTarget;
  bool changesPose =
      command == 'b' || command == 's' || command == 't' || command == 'c';
  if (changesPose && !legsOn)
    return (void)Serial.println("the legs are off - 'h' first");

  if (line == "?") {
    help();
  } else if (line == "h") {
    moveBody(standPose());
  } else if (line == "z") {
    moveBody(restPose());
  } else if (command == 'b') {
    if (sscanf(args.c_str(), "%f", &target.height) != 1)
      return (void)Serial.println("usage: b <height mm>");
    moveBody(target);
  } else if (command == 's') {
    if (sscanf(args.c_str(), "%f %f", &target.forward, &target.left) != 2)
      return (void)Serial.println("usage: s <forward> <left> (mm)");
    moveBody(target);
  } else if (command == 't') {
    if (sscanf(args.c_str(), "%f %f %f", &target.roll, &target.pitch,
               &target.yaw) != 3)
      return (void)Serial.println("usage: t <roll> <pitch> <yaw> (deg)");
    moveBody(target);
  } else if (line == "c") {
    target = {0, 0, target.height, 0, 0, 0};
    moveBody(target);
  } else if (line == "p") {
    // Printed below, like after every other command.
  } else if (line == "o") {
    outputsOff();
  } else {
    return (void)Serial.println("unknown command (? for help)");
  }
  if (line != "?")
    printPose();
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

  Serial.printf("\nstand ready (%s) - servos are off until you send a "
                "command\n",
                saved ? "calibration from flash"
                      : "defaults from robot_config.h");
  help();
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
  if (millis() - lastUpdateMs >= UPDATE_MS) {
    lastUpdateMs = millis();
    updateBody();
  }
}

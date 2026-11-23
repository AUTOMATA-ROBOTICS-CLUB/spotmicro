// Step 4: leg inverse kinematics. You give a foot position; the IK
// (include/leg_kinematics.h) works out the hip, femur and knee angles, and the
// calibration table from step 3 turns those into servo pulses. Feet move to
// their target in a straight line at FOOT_SPEED_MM_S.
//
// Foot positions are in millimetres in the leg frame, the same for every leg
// (see leg_kinematics.h):
//   forward  towards the robot's front
//   outward  away from the body
//   up       up, from the hip axis (so the foot is always negative)
// Standing (the calibration's standing pose) is about (-5, 0, -146).
//
// Commands:
//   leg <fl|fr|rl|rr|all>  select one leg, or all four (the default)
//   f <fwd> <out> <up>     move the foot to this position (mm)
//   m <fwd> <out> <up>     move the foot by this much (mm)
//   h                      stand          z    rest (body lowered)
//   p                      print foot positions and joint angles
//   o                      outputs off (servos limp)
//   ?                      help
//
// Example, with the robot held up: "leg fl", "h", then "m 40 0 0" moves the
// front-left foot 40 mm forward, and "m 0 0 30" lifts it 30 mm.
//
// Nothing moves until you send a command. A leg that is off has no known
// position, so it is switched on in the rest pose (close to how the robot
// lies when limp) and then moves smoothly to the target, e.g. rising to
// standing on "h". Switching on straight at standing would snap each leg up
// in turn and tip the robot.

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Wire.h>

#include "leg_kinematics.h"
#include "robot_config.h"
#include "servo_cal.h"

// ---- Settings ---------------------------------------------------------------

// How fast a foot moves along its straight line.
constexpr float FOOT_SPEED_MM_S = 50.0f;
// How often the servos are updated (one 50 Hz servo frame).
constexpr uint32_t UPDATE_MS = 20;
// Moves are checked for reachability every this many mm along the line.
constexpr float CHECK_STEP_MM = 2.0f;

constexpr int LEG_COUNT = 4;
// Same order as the joints in robot_config.h: leg n has joints 3n (hip),
// 3n + 1 (femur) and 3n + 2 (knee).
constexpr const char *LEG_NAMES[LEG_COUNT] = {"fl", "fr", "rl", "rr"};

// ---- State ------------------------------------------------------------------

Adafruit_PWMServoDriver pca(PCA9685_ADDR, Wire);
ServoCal cal[SERVO_COUNT];

struct Leg {
  // Servos switched on (and so the foot position known).
  bool on = false;
  // Where the foot is being sent now.
  FootPosition position;
  // Where it is heading.
  FootPosition target;
};
Leg legs[LEG_COUNT];

// One leg (0-3), or -1 for all.
int selectedLeg = -1;
// The calibration's standing and rest poses as foot positions (set in
// setup()).
FootPosition standFoot, restFoot;
uint32_t lastUpdateMs = 0;

// ---- Foot position helpers --------------------------------------------------

float distance(const FootPosition &a, const FootPosition &b) {
  float df = b.forward - a.forward, dout = b.outward - a.outward,
        dup = b.up - a.up;
  return sqrtf(df * df + dout * dout + dup * dup);
}

// The point a fraction t (0..1) of the way from a to b.
FootPosition along(const FootPosition &a, const FootPosition &b, float t) {
  return {a.forward + (b.forward - a.forward) * t,
          a.outward + (b.outward - a.outward) * t, a.up + (b.up - a.up) * t};
}

// Moves `from` at most maxStep mm towards `to`.
FootPosition stepTowards(const FootPosition &from, const FootPosition &to,
                         float maxStep) {
  float gap = distance(from, to);
  return gap <= maxStep ? to : along(from, to, maxStep / gap);
}

// ---- Joint angles -> servo pulses -------------------------------------------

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

// Why the foot can't go to a position, or nullptr if it can.
const char *problemWith(int leg, const FootPosition &foot) {
  LegAngles angles;
  uint16_t pulses[3];
  if (!legInverse(foot, angles))
    return "out of the leg's reach";
  if (!anglesToPulses(leg, angles, pulses))
    return "past a servo's safe range";
  return nullptr;
}

// Checks the whole straight line from `from` to `to`, not just its end: the
// leg could pass through a pose it can't reach on the way.
const char *problemWithLine(int leg, const FootPosition &from,
                            const FootPosition &to) {
  int steps = ceilf(distance(from, to) / CHECK_STEP_MM);
  for (int i = 1; i <= steps; i++)
    if (const char *problem =
            problemWith(leg, along(from, to, float(i) / steps)))
      return problem;
  return problemWith(leg, to);
}

// ---- Driving the servos -----------------------------------------------------

// Sends the leg's servos the pulses for `foot` (already checked).
void driveLeg(int leg, const FootPosition &foot) {
  LegAngles angles;
  uint16_t pulses[3];
  if (!legInverse(foot, angles) || !anglesToPulses(leg, angles, pulses))
    return;
  for (int i = 0; i < 3; i++) {
    pca.setPWM(cal[leg * 3 + i].channel, 0, pulses[i]);
    // Switching on: one servo at a time, so 12 servos starting together
    // don't trip the power supply.
    if (!legs[leg].on)
      delay(40);
  }
  legs[leg].position = foot;
  legs[leg].on = true;
}

void outputsOff() {
  for (int channel = 0; channel < PCA_CHANNELS; channel++)
    pca.setPWM(channel, 0, 4096); // full-off bit: no pulse
  for (Leg &leg : legs)
    leg.on = false;
}

// Where a leg that is off is switched on before it moves to `target`: the
// rest pose, or if a joint can't quite reach rest, the first point on the way
// from rest to `target` that it can reach.
FootPosition switchOnPosition(int leg, const FootPosition &target) {
  int steps = ceilf(distance(restFoot, target) / CHECK_STEP_MM);
  for (int i = 0; i < steps; i++) {
    FootPosition point = along(restFoot, target, float(i) / steps);
    if (!problemWith(leg, point))
      return point;
  }
  return target;
}

// Starts moving a foot to `target`. Returns false (and prints why) if the
// foot can't get there.
bool moveFoot(int leg, const FootPosition &target) {
  Leg &l = legs[leg];
  FootPosition from = l.on ? l.position : switchOnPosition(leg, target);
  if (const char *problem = problemWithLine(leg, from, target)) {
    Serial.printf("%s: (%.0f, %.0f, %.0f) is %s - not moving\n", LEG_NAMES[leg],
                  target.forward, target.outward, target.up, problem);
    return false;
  }
  l.target = target;
  // Switch on at the start; updateFeet() then moves the foot from there.
  if (!l.on)
    driveLeg(leg, from);
  return true;
}

// Every UPDATE_MS: each moving foot takes one step along its line.
void updateFeet() {
  const float maxStep = FOOT_SPEED_MM_S * UPDATE_MS / 1000.0f;
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    Leg &l = legs[leg];
    if (!l.on || distance(l.position, l.target) == 0.0f)
      continue;
    driveLeg(leg, stepTowards(l.position, l.target, maxStep));
  }
}

// ---- Serial commands --------------------------------------------------------

// Runs fn on the selected leg, or on every leg when all are selected.
template <typename Fn> void forSelectedLegs(Fn fn) {
  for (int leg = 0; leg < LEG_COUNT; leg++)
    if (selectedLeg < 0 || selectedLeg == leg)
      fn(leg);
}

void printLeg(int leg) {
  const Leg &l = legs[leg];
  if (!l.on)
    return (void)Serial.printf("  %s  off\n", LEG_NAMES[leg]);
  LegAngles angles;
  legInverse(l.target, angles);
  Serial.printf("  %s  foot %6.1f %6.1f %6.1f mm   hip %6.1f  femur %6.1f  "
                "knee %6.1f deg\n",
                LEG_NAMES[leg], l.target.forward, l.target.outward, l.target.up,
                angles.hip, angles.femur, angles.knee);
}

void printLegs() {
  Serial.println("  leg  foot: forward outward up      joint angles");
  forSelectedLegs(printLeg);
}

void help() {
  Serial.println("\nleg <fl|fr|rl|rr|all> select | f <fwd> <out> <up> go to "
                 "(mm) | m <fwd> <out> <up> move by (mm)");
  Serial.println("h stand | z rest | p print | o off | ? help");
  Serial.printf("feet: forward, outward (away from the body), up from the hip "
                "axis; standing = (%.0f, %.0f, %.0f)\n",
                standFoot.forward, standFoot.outward, standFoot.up);
}

// Reads three numbers, e.g. "40 0 -120". Returns false if there aren't three.
bool readPosition(const String &text, FootPosition &position) {
  return sscanf(text.c_str(), "%f %f %f", &position.forward, &position.outward,
                &position.up) == 3;
}

void handle(String line) {
  line.trim();
  if (line.isEmpty())
    return;
  char command = line[0];
  String args = line.substring(1);
  args.trim();

  if (line == "?") {
    help();
  } else if (line.startsWith("leg")) {
    String name = line.substring(3);
    name.trim();
    if (name == "all") {
      selectedLeg = -1;
    } else {
      int found = -1;
      for (int leg = 0; leg < LEG_COUNT; leg++)
        if (name == LEG_NAMES[leg])
          found = leg;
      if (found < 0)
        return (void)Serial.println("usage: leg <fl|fr|rl|rr|all>");
      selectedLeg = found;
    }
    printLegs();
  } else if (command == 'f') {
    FootPosition target;
    if (!readPosition(args, target))
      return (void)Serial.println("usage: f <forward> <outward> <up> (mm)");
    forSelectedLegs([&](int leg) { moveFoot(leg, target); });
    printLegs();
  } else if (command == 'm') {
    FootPosition offset;
    if (!readPosition(args, offset))
      return (void)Serial.println("usage: m <forward> <outward> <up> (mm)");
    forSelectedLegs([&](int leg) {
      if (!legs[leg].on)
        return (void)Serial.printf("%s is off - 'h' first\n", LEG_NAMES[leg]);
      const FootPosition &from = legs[leg].target;
      moveFoot(leg, {from.forward + offset.forward,
                     from.outward + offset.outward, from.up + offset.up});
    });
    printLegs();
  } else if (line == "h") {
    forSelectedLegs([](int leg) { moveFoot(leg, standFoot); });
    printLegs();
  } else if (line == "z") {
    forSelectedLegs([](int leg) { moveFoot(leg, restFoot); });
    printLegs();
  } else if (line == "p") {
    printLegs();
  } else if (line == "o") {
    outputsOff();
    printLegs();
  } else {
    Serial.println("unknown command (? for help)");
  }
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
  standFoot = legForward({STAND_ANGLE[0], STAND_ANGLE[1], STAND_ANGLE[2]});
  restFoot = legForward({REST_ANGLE[0], REST_ANGLE[1], REST_ANGLE[2]});

  Serial.printf("\nleg_ik ready (%s) - servos are off until you send a "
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
    updateFeet();
  }
}

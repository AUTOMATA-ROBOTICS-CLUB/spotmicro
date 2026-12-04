// Step 3: calibration table. Each joint gets a PCA9685 channel, a centre pulse
// (the pulse that puts it in the reference pose), a direction and ticks per
// degree, saved in flash. From here on joints are driven by angle instead of
// raw pulses.
//
// Reference pose (every joint at its centre): hips with the leg straight down,
// upper legs vertical, knees at a right angle. Angles: hip 0 = straight down,
// femur 0 = vertical (negative = back), knee 0 = straight (positive = bent).
// Standing is femur -58, knee 107.
//
// Commands:
//   j <0-11>  select a joint             a        select all joints
//   h         selection to standing      z        selection to rest
//   g <deg>   selection to a joint angle
//             (h, z and g move slowly; the first one after power-up switches
//             the servos on one by one in the rest pose, then moves them)
//   + / -     nudge the centre by 1      ++ / --  by 10
//   k <deg>   mark "this joint is really at <deg> now". Two marks at least
//             30 deg apart set the direction, ticks per degree and centre from
//             the pulses: g near an angle you can check (straight, square),
//             + / - until it's exact, k; then the same at a second angle
//   d         flip direction             t <x>    set ticks per degree
//   m <0-15>  move the joint to another PCA9685 channel
//   l         list the table and the angles each joint can reach
//   w         write to flash             r        reload from flash
//   x         reset to the defaults in robot_config.h
//   o         outputs off (servos limp)  ?        help
//   i         live body level from the GY-87 on / off
//   i0        zero the level: this is level now (saved in flash)
//
// Levelling with the GY-87: put the body on a flat box on the table you'll
// stand it on, legs hanging free, and send i0. Then stand it (a, h) and send i:
// the readout says which hips are lower. Select a joint of the low leg(s) and
// nudge its centre (+ / -) until the readout is level, then w.
//
// Nothing moves until you send a command, so the robot doesn't jump at
// power-up.

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Wire.h>

#include "imu.h"
#include "robot_config.h"
#include "servo_cal.h"

Adafruit_PWMServoDriver pca(PCA9685_ADDR, Wire);

ServoCal cal[SERVO_COUNT];
float angle[SERVO_COUNT];  // joint angle being sent now (degrees)
float target[SERVO_COUNT]; // where the joint is heading
bool on[SERVO_COUNT] = {};
uint16_t sentPwm[SERVO_COUNT]; // pulse on the wire now
struct Mark {
  bool set;
  float deg;
  uint16_t pwm;
} mark[SERVO_COUNT] = {}; // last 'k' per joint
uint32_t lastMoveMs = 0;
int selected = 0;   // joint, or -1 for all
bool dirty = false; // table changed since the last write/load
bool imuFound = false;
Tilt imuZero;           // reading with the body level
bool showLevel = false; // 'i' readout running
uint32_t lastLevelMs = 0;

void drive(int j) {
  float ticks = angleToTicks(cal[j], j, angle[j]);
  uint16_t pwm = constrain(lroundf(ticks), PWM_MIN, PWM_MAX);
  if (pwm != lroundf(ticks) && angle[j] == target[j])
    Serial.printf("%s clamped to %u (safe range %u-%u)\n", SERVO_NAMES[j], pwm,
                  PWM_MIN, PWM_MAX);
  pca.setPWM(cal[j].channel, 0, pwm);
  sentPwm[j] = pwm;
  on[j] = true;
}

void outputsOff() {
  for (int ch = 0; ch < PCA_CHANNELS; ch++)
    pca.setPWM(ch, 0, 4096); // full-off bit: no pulse
  for (int j = 0; j < SERVO_COUNT; j++)
    on[j] = false;
}

// Where a joint that is off gets switched on. It has no known position, so use
// the rest pose: close to how the robot lies when limp, so the joint barely
// jumps. If the rest pose is outside the joint's pulse range, use deg instead.
float switchOnAngle(int j, float deg) {
  float rest = REST_ANGLE[j % 3];
  float ticks = angleToTicks(cal[j], j, rest);
  if (ticks < PWM_MIN || ticks > PWM_MAX)
    return deg;
  return rest;
}

// Moves a joint slowly to deg. A joint that is off is switched on first (see
// switchOnAngle()), one at a time so 12 servos starting together don't trip
// the power supply; loop() then moves it to deg at MOVE_DEG_PER_S.
void moveTo(int j, float deg) {
  target[j] = deg;
  if (on[j])
    return;
  angle[j] = switchOnAngle(j, deg);
  drive(j);
  delay(40);
}

// Runs fn on the selected joint, or on every joint when all are selected.
template <typename Fn> void forSelection(Fn fn) {
  for (int j = 0; j < SERVO_COUNT; j++)
    if (selected < 0 || selected == j)
      fn(j);
}

void printJoint(int j) {
  float a1 = ticksToAngle(cal[j], j, PWM_MIN),
        a2 = ticksToAngle(cal[j], j, PWM_MAX);
  Serial.printf("  %2d %-9s ch %2d  centre %3u  dir %+d  %.2f t/deg  reach "
                "%4.0f..%-4.0f  %s\n",
                j, SERVO_NAMES[j], cal[j].channel, cal[j].center, cal[j].dir,
                cal[j].ticksPerDeg, min(a1, a2), max(a1, a2),
                on[j] ? String(target[j], 1).c_str() : "off");
}

void list() {
  Serial.println(
      "  joint          channel centre dir  ticks/deg  reachable deg  angle");
  for (int j = 0; j < SERVO_COUNT; j++)
    printJoint(j);
  if (dirty)
    Serial.println("  (changed - 'w' to save)");
}

void printState() {
  if (selected < 0)
    return list();
  printJoint(selected);
}

// Body tilt from the GY-87, and how much lower the low side's hips are: front
// and rear hips are BODY_L apart, left and right BODY_W.
void printLevel() {
  Tilt raw = readRawTilt(4);
  // With the board mounted upside down roll reads near +-180, so a small
  // tilt can wrap from +179 to -179: bring the difference back to -180..180.
  float pitch = remainderf(raw.pitch - imuZero.pitch, 360.0f);
  float roll = remainderf(raw.roll - imuZero.roll, 360.0f);
  float frontDropMm = BODY_L * 1000.0f * sinf(-pitch * DEG_TO_RAD);
  float rightDropMm = BODY_W * 1000.0f * sinf(roll * DEG_TO_RAD);
  Serial.printf("level: %s %.1f mm lower (pitch %+.1f deg) | %s %.1f mm lower "
                "(roll %+.1f deg)\n",
                frontDropMm >= 0 ? "front" : "rear", fabsf(frontDropMm), pitch,
                rightDropMm >= 0 ? "right" : "left", fabsf(rightDropMm), roll);
}

void help() {
  Serial.println("\nj <0-11> select | a all | h stand | z rest | g <deg> go | "
                 "+ - ++ -- nudge centre");
  Serial.println("k <deg> mark real angle (2 marks = auto dir, ticks/deg, "
                 "centre) | d flip dir | t <x> ticks/deg");
  Serial.println(
      "m <0-15> channel | l list | w save | r reload | x defaults | o off");
  Serial.println("i level readout on/off | i0 zero the level (body on a flat "
                 "box, legs free)");
  Serial.println("angles: hip 0 = straight down, femur 0 = vertical (- = "
                 "back), knee 0 = straight");
  list();
}

// 'k': the selected joint is at deg with the pulse being sent now. With an
// earlier mark far enough away, the two (angle, pulse) points give the line
// pulse = centre + dir * ticksPerDeg * (angle - ref).
void markAngle(float deg) {
  int j = selected;
  if (!on[j] || angle[j] != target[j])
    return (void)Serial.println("move the joint there first (g <deg>, + / -)");
  Mark &m = mark[j];
  if (m.set && fabsf(deg - m.deg) >= 30.0f) {
    // Ticks per degree, signed.
    float slope = (float(sentPwm[j]) - m.pwm) / (deg - m.deg);
    if (fabsf(slope) < 1.0f || fabsf(slope) > 5.0f) {
      Serial.printf("%.2f ticks/deg is not plausible for an MG996R - check "
                    "both angles, mark again\n",
                    fabsf(slope));
      m = {true, deg, sentPwm[j]};
      return;
    }
    ServoCal &c = cal[j];
    c.dir = slope > 0 ? 1 : -1;
    c.ticksPerDeg = fabsf(slope);
    c.center = constrain(lroundf(sentPwm[j] + slope * (refAngle(j) - deg)),
                         PWM_MIN, PWM_MAX);
    // The new line passes through the current pulse: no jump.
    angle[j] = target[j] = deg;
    dirty = true;
    Serial.printf("%s: from %.0f and %.0f deg -> dir %+d, %.2f ticks/deg, "
                  "centre %u ('w' to save)\n",
                  SERVO_NAMES[j], m.deg, deg, c.dir, c.ticksPerDeg, c.center);
  } else {
    Serial.printf("marked %.0f deg at pulse %u - now mark a second angle at "
                  "least 30 deg away\n",
                  deg, sentPwm[j]);
  }
  m = {true, deg, sentPwm[j]};
}

bool needOne(const char *what) {
  if (selected >= 0)
    return true;
  Serial.printf("select one joint first (j <0-11>) to %s\n", what);
  return false;
}

void handle(String line) {
  line.trim();
  if (line.isEmpty())
    return;
  char cmd = line[0];
  String arg = line.substring(1);
  arg.trim();

  if (line == "?")
    return help();
  if (line == "l")
    return list();
  if (cmd == 'j') {
    long j = arg.toInt();
    if (arg.isEmpty() || j < 0 || j >= SERVO_COUNT)
      return (void)Serial.println("joint must be 0-11");
    selected = j;
  } else if (line == "a") {
    selected = -1;
  } else if (line == "h") {
    forSelection([](int j) { moveTo(j, STAND_ANGLE[j % 3]); });
  } else if (line == "z") {
    forSelection([](int j) { moveTo(j, REST_ANGLE[j % 3]); });
  } else if (cmd == 'g') {
    if (arg.isEmpty())
      return (void)Serial.println("usage: g <degrees>");
    float deg = arg.toFloat();
    forSelection([deg](int j) { moveTo(j, deg); });
  } else if (line == "+" || line == "-" || line == "++" || line == "--") {
    if (!needOne("nudge its centre"))
      return;
    int step = line.length() == 2 ? 10 : 1;
    ServoCal &c = cal[selected];
    c.center =
        constrain(c.center + (cmd == '+' ? step : -step), PWM_MIN, PWM_MAX);
    // The joint moves with its centre, so you can line it up by eye. A joint
    // that is off is switched on and moves slowly to the reference pose.
    if (on[selected])
      drive(selected);
    else
      moveTo(selected, refAngle(selected));
    dirty = true;
  } else if (cmd == 'k') {
    if (!needOne("mark its angle"))
      return;
    if (arg.isEmpty())
      return (void)Serial.println("usage: k <degrees>");
    markAngle(arg.toFloat());
  } else if (line == "d") {
    if (!needOne("flip its direction"))
      return;
    cal[selected].dir = -cal[selected].dir;
    if (on[selected])
      drive(selected);
    dirty = true;
  } else if (cmd == 't') {
    float tpd = arg.toFloat();
    if (tpd < 1.0f || tpd > 5.0f)
      return (void)Serial.println("ticks per degree must be 1-5 (MG996R ~2.2)");
    forSelection([tpd](int j) {
      cal[j].ticksPerDeg = tpd;
      if (on[j])
        drive(j);
    });
    dirty = true;
  } else if (cmd == 'm') {
    if (!needOne("move it to another channel"))
      return;
    long ch = arg.toInt();
    if (arg.isEmpty() || ch < 0 || ch >= PCA_CHANNELS)
      return (void)Serial.println("channel must be 0-15");
    for (int j = 0; j < SERVO_COUNT; j++)
      if (j != selected && cal[j].channel == ch)
        Serial.printf("warning: %s is also on ch %ld\n", SERVO_NAMES[j], ch);
    pca.setPWM(cal[selected].channel, 0, 4096);
    cal[selected].channel = ch;
    if (on[selected])
      drive(selected);
    dirty = true;
  } else if (line == "w") {
    if (!saveCal(cal))
      return (void)Serial.println(
          "saving FAILED - flash doesn't hold this table (try again)");
    dirty = false;
    Serial.println("saved to flash and read back OK - this table loads at "
                   "every power-up");
    return list();
  } else if (line == "r" || line == "x") {
    outputsOff();
    if (line == "x")
      memcpy(cal, DEFAULT_CAL, sizeof(DEFAULT_CAL));
    else
      Serial.println(loadCal(cal) ? "loaded from flash"
                                  : "nothing saved - using defaults");
    dirty = line == "x";
    return list();
  } else if (line == "o") {
    outputsOff();
  } else if (line == "i" || line == "i0") {
    if (!imuFound)
      return (void)Serial.println(
          "GY-87 not found at 0x68 - check its wiring with i2c_scan");
    if (line == "i0") {
      imuZero = readRawTilt(200);
      saveImuZero(imuZero);
      Serial.println("zeroed: this is level now (saved to flash)");
    } else {
      showLevel = !showLevel;
      Serial.println(showLevel ? "level readout on ('i' to stop)"
                               : "level readout off");
    }
    return;
  } else {
    Serial.println("unknown command (? for help)");
    return;
  }
  printState();
}

#include "calibrate_keys.h"
#include "wifi.h"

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
  if (!imuFound)
    Serial.printf("GY-87 not found at 0x68 on SDA %d / SCL %d - level "
                  "readout off (run i2c_scan to find out why)\n",
                  IMU_SDA_PIN, IMU_SCL_PIN);
  bool saved = loadCal(cal);
  for (int j = 0; j < SERVO_COUNT; j++)
    angle[j] = target[j] = refAngle(j);
  Serial.printf(
      "\ncalibrate ready (%s) - servos are off until you send a command\n",
      saved ? "table loaded from flash" : "defaults from robot_config.h");
  help();

  // Wifi server start
  udpBegin();
}

void loop() {
  udpLoop();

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
  if (showLevel && millis() - lastLevelMs >= 500) {
    lastLevelMs = millis();
    printLevel();
  }
  if (millis() - lastMoveMs >= 20) {
    lastMoveMs = millis();
    const float step = MOVE_DEG_PER_S * 0.02f;
    for (int j = 0; j < SERVO_COUNT; j++) {
      if (!on[j] || angle[j] == target[j])
        continue;
      float diff = target[j] - angle[j];
      angle[j] =
          fabsf(diff) <= step ? target[j] : angle[j] + copysignf(step, diff);
      drive(j);
    }
  }
}

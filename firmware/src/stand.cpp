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
//
// Step 6, WiFi control: the robot runs the "RobotController" access point
// (wifi.h). Join it and either
//   - open http://192.168.4.1/ for buttons and sliders (stand_page.h), or
//   - run the Linux client (src/pc_controller.cpp) and use the keys in
//     onKey() below.
// Both send the same commands as the serial monitor.

#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <WebServer.h>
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
// How far one key press from the Linux client moves the body.
constexpr float KEY_SHIFT_MM = 5.0f;
constexpr float KEY_TILT_DEG = 2.0f;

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
// way. Prints the problem to `out` and returns false if there is one.
bool pathIsReachable(const BodyPose &from, const BodyPose &to, Print &out) {
  int steps = int(fmaxf(1.0f, ceilf(moveTime(from, to) * 1000 / UPDATE_MS)));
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

// ---- Commands ---------------------------------------------------------------
// The same commands come from the serial monitor, the web page and the Linux
// client's keys.

// The body pose the robot is heading for, on one line.
void printBody(Print &out) {
  if (!legsOn)
    return (void)out.println("  off");
  const BodyPose &p = moveTarget;
  out.printf("  body: shift %.0f fwd %.0f left mm | height %.0f mm | roll "
             "%.1f pitch %.1f yaw %.1f deg\n",
             p.forward, p.left, p.height, p.roll, p.pitch, p.yaw);
}

// The body pose, then each leg's foot position and joint angles.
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
  out.println("c centre | p print | o off | ? help");
  out.printf("pitch + = nose up, roll + = right side down, yaw + = nose "
             "left; standing height %.0f mm, rest %.0f mm\n",
             standHeight, restHeight);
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
  // b, s, t and c change the pose the body is heading for.
  BodyPose target = moveTarget;
  bool changesPose =
      command == 'b' || command == 's' || command == 't' || command == 'c';
  if (changesPose && !legsOn) {
    out.println("the legs are off - 'h' first");
    return false;
  }

  if (line == "?") {
    help(out);
    return false;
  } else if (line == "h") {
    moveBody(standPose(), out);
  } else if (line == "z") {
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

// ---- WiFi: Linux client keys ------------------------------------------------

// Linux evdev key codes from src/pc_controller.cpp (see wifi.h).
void onKey(int32_t code) {
  const float mm = KEY_SHIFT_MM, deg = KEY_TILT_DEG;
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

  // ---- DualSense ----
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
  default:
    Serial.printf("unmapped key %ld\n", (long)code);
  }
}

#include "wifi.h"

// ---- WiFi: web page ---------------------------------------------------------

#include "stand_page.h"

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

// Replies with the pose the body is heading for, the limits (for the
// sliders' ranges) and `message`.
void sendState(const String &message) {
  const BodyPose &p = moveTarget;
  char numbers[320];
  snprintf(numbers, sizeof(numbers),
           "{\"on\":%s,\"height\":%.1f,\"forward\":%.1f,\"left\":%.1f,"
           "\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"limits\":{"
           "\"minHeight\":%.0f,\"maxHeight\":%.0f,\"shift\":%.0f,"
           "\"tilt\":%.0f},\"message\":",
           legsOn ? "true" : "false", p.height, p.forward, p.left, p.roll,
           p.pitch, p.yaw, ceilf(restHeight), MAX_HEIGHT_MM, MAX_SHIFT_MM,
           MAX_TILT_DEG);
  String trimmed = message;
  trimmed.trim();
  server.send(200, "application/json",
              String(numbers) + jsonString(trimmed) + "}");
}

void webBegin() {
  server.on("/", [] { server.send(200, "text/html", STAND_PAGE); });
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
  server.handleClient();
  if (millis() - lastUpdateMs >= UPDATE_MS) {
    lastUpdateMs = millis();
    updateBody();
  }
}

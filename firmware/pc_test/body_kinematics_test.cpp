// PC test for include/body_kinematics.h: checks that each body pose puts the
// feet where geometry says they must be.
//
// Build and run (from firmware/):
//   g++ -std=c++17 -Wall -I include -o pc_test/body_kinematics_test
//       pc_test/body_kinematics_test.cpp && pc_test/body_kinematics_test

#include <cstdio>

#include "body_kinematics.h"

int failures = 0;

void check(bool ok, const char *what) {
  if (!ok) {
    printf("FAIL: %s\n", what);
    failures++;
  }
}

bool near(float a, float b, float tolerance = 0.01f) {
  return fabsf(a - b) <= tolerance;
}

bool nearFoot(const FootPosition &a, const FootPosition &b,
              float tolerance = 0.01f) {
  return near(a.forward, b.forward, tolerance) &&
         near(a.outward, b.outward, tolerance) && near(a.up, b.up, tolerance);
}

constexpr float FOOT_FORWARD = -5.0f;
constexpr float HEIGHT = 146.0f;

void printFeet(const char *title, const BodyPose &pose) {
  printf("%s\n", title);
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    FootPosition foot = footForPose(leg, pose, FOOT_FORWARD);
    printf("  %s  %7.2f %7.2f %7.2f\n", LEG_NAMES[leg], foot.forward,
           foot.outward, foot.up);
  }
}

// -- Neutral pose: every foot straight below its leg origin --
void testNeutral() {
  BodyPose pose = {0, 0, HEIGHT, 0, 0, 0};
  printFeet("neutral", pose);
  for (int leg = 0; leg < LEG_COUNT; leg++)
    check(nearFoot(footForPose(leg, pose, FOOT_FORWARD),
                   {FOOT_FORWARD, 0, -HEIGHT}),
          "neutral: foot under its leg origin at -height");
}

// -- Shifting the body moves every foot the other way --
void testShift() {
  BodyPose pose = {20, 10, HEIGHT, 0, 0, 0};
  printFeet("body 20 mm forward, 10 mm left", pose);
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    // 10 mm left is 10 mm inward for the left legs, outward for the right.
    FootPosition expected = {FOOT_FORWARD - 20, LEG_SIDE[leg] * -10, -HEIGHT};
    check(nearFoot(footForPose(leg, pose, FOOT_FORWARD), expected),
          "shift: feet move the opposite way");
  }
}

// -- Nose up: front legs reach further down, rear legs fold up, by about
// half the body length times sin(pitch) --
void testPitch() {
  BodyPose pose = {0, 0, HEIGHT, 0, 10, 0};
  printFeet("pitch 10 deg (nose up)", pose);
  float drop = BODY_L_MM / 2 * sinf(10 / DEG_PER_RAD);
  FootPosition front = footForPose(0, pose, FOOT_FORWARD);
  FootPosition rear = footForPose(2, pose, FOOT_FORWARD);
  // Turning also tilts the down direction, so allow a few mm.
  check(near(front.up, -HEIGHT - drop, 4.0f), "pitch: front legs extend");
  check(near(rear.up, -HEIGHT + drop, 4.0f), "pitch: rear legs fold");
  check(front.up < rear.up, "pitch: front foot further below than rear");
}

// -- Right side down: right legs fold, left legs extend --
void testRoll() {
  BodyPose pose = {0, 0, HEIGHT, 8, 0, 0};
  printFeet("roll 8 deg (right side down)", pose);
  FootPosition left = footForPose(0, pose, FOOT_FORWARD);
  FootPosition right = footForPose(1, pose, FOOT_FORWARD);
  check(left.up < -HEIGHT, "roll: left legs extend");
  check(right.up > -HEIGHT, "roll: right legs fold");
}

// -- Yaw: the feet stay at the same distance from the body centre --
void testYaw() {
  BodyPose pose = {0, 0, HEIGHT, 0, 0, 10};
  printFeet("yaw 10 deg (nose left)", pose);
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    FootPosition foot = footForPose(leg, pose, FOOT_FORWARD);
    check(near(foot.up, -HEIGHT), "yaw: height unchanged");
  }
  // Nose left: the front feet end up to the right of where the body now
  // points, so the front-left foot moves inward and the front-right outward.
  check(footForPose(0, pose, FOOT_FORWARD).outward < 0,
        "yaw: front-left foot moves inward");
  check(footForPose(1, pose, FOOT_FORWARD).outward > 0,
        "yaw: front-right foot moves outward");
}

// -- The standing pose from the calibration is a neutral body pose --
void testStandingPose() {
  FootPosition stand =
      legForward({STAND_ANGLE[0], STAND_ANGLE[1], STAND_ANGLE[2]});
  BodyPose pose = {0, 0, -stand.up, 0, 0, 0};
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    LegAngles angles;
    check(legInverse(footForPose(leg, pose, stand.forward), angles),
          "standing pose reachable");
    check(near(angles.hip, STAND_ANGLE[0], 0.05f) &&
              near(angles.femur, STAND_ANGLE[1], 0.05f) &&
              near(angles.knee, STAND_ANGLE[2], 0.05f),
          "standing body pose gives the calibration's standing angles");
  }
}

int main() {
  testNeutral();
  testShift();
  testPitch();
  testRoll();
  testYaw();
  testStandingPose();
  printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n",
         failures);
  return failures ? 1 : 0;
}

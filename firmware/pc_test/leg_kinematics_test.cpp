// PC test for include/leg_kinematics.h: checks the leg IK against the
// simulator's (simulation/src/reference_gait/firmware_gait.py) and that the IK and
// forward kinematics undo each other.
//
// Build and run (from firmware/):
//   g++ -std=c++17 -Wall -I include -o pc_test/leg_kinematics_test
//       pc_test/leg_kinematics_test.cpp && pc_test/leg_kinematics_test

#include <cstdio>

#include "leg_kinematics.h"

int failures = 0;

void check(bool ok, const char *what) {
  if (!ok) {
    printf("FAIL: %s\n", what);
    failures++;
  }
}

bool near(float a, float b, float tolerance) {
  return fabsf(a - b) <= tolerance;
}

// -- Same angles as the simulator's leg_ik for the same foot positions --
void testAgainstSimulator() {
  struct Case {
    FootPosition foot;
    LegAngles expected;
  } cases[] = {
      {{0, 0, -148}, {0.00f, -55.30f, 105.96f}},
      {{30, 20, -130}, {8.46f, -43.74f, 108.52f}},
      {{-40, -15, -160}, {-5.45f, -66.44f, 98.00f}},
      {{0, 30, -120}, {13.28f, -58.76f, 112.31f}},
  };
  for (const Case &c : cases) {
    LegAngles angles;
    bool reached = legInverse(c.foot, angles);
    printf("foot (%5.0f %5.0f %5.0f) -> hip %6.2f  femur %6.2f  knee %6.2f\n",
           c.foot.forward, c.foot.outward, c.foot.up, angles.hip, angles.femur,
           angles.knee);
    check(reached, "foot should be reachable");
    check(near(angles.hip, c.expected.hip, 0.02f) &&
              near(angles.femur, c.expected.femur, 0.02f) &&
              near(angles.knee, c.expected.knee, 0.02f),
          "angles should match the simulator");
  }
}

// -- legForward(legInverse(foot)) gives the same foot back --
void testRoundTrip() {
  int checked = 0;
  for (float forward = -80; forward <= 80; forward += 10)
    for (float outward = -40; outward <= 40; outward += 10)
      for (float up = -200; up <= -80; up += 10) {
        FootPosition foot = {forward, outward, up};
        LegAngles angles;
        if (!legInverse(foot, angles))
          continue;
        FootPosition back = legForward(angles);
        check(near(back.forward, forward, 0.05f) &&
                  near(back.outward, outward, 0.05f) &&
                  near(back.up, up, 0.05f),
              "round trip should return the same foot position");
        checked++;
      }
  printf("round trip: %d positions\n", checked);
}

// -- The calibration poses and positions out of reach --
void testPosesAndLimits() {
  FootPosition stand =
      legForward({STAND_ANGLE[0], STAND_ANGLE[1], STAND_ANGLE[2]});
  printf("standing foot: (%.1f %.1f %.1f)\n", stand.forward, stand.outward,
         stand.up);
  check(near(stand.outward, 0, 0.01f), "standing foot is under the hip");

  LegAngles angles;
  // Further than the leg is long.
  check(!legInverse({0, 0, -250}, angles), "250 mm down is out of reach");
  // Inside the hip axis.
  check(!legInverse({0, -COXA_MM, 0}, angles), "hip axis is out of reach");
}

int main() {
  testAgainstSimulator();
  testRoundTrip();
  testPosesAndLimits();
  printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}

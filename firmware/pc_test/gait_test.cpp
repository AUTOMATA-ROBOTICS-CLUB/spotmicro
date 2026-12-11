// PC test for include/gait.h: checks the swing and stance curves against the
// simulator's (simulation/src/reference_gait/firmware_gait.py), that each foot's path
// joins up, that diagonal legs move together, and that a whole cycle at full
// stride stays within the legs' reach.
//
// Build and run (from firmware/):
//   g++ -std=c++17 -Wall -I include -o pc_test/gait_test pc_test/gait_test.cpp
//       && pc_test/gait_test

#include <cstdio>

#include "gait.h"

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

constexpr float FOOT_FORWARD = -5.0f;
constexpr float HEIGHT = 20.0f; // step height
constexpr float DEPTH = 2.0f;   // stance press

// The front-right leg's cycle starts at phase 0, so its stance runs from phase
// 0 to STANCE_FRACTION and its swing from there to 1.
float stancePhase(float t) { return t * STANCE_FRACTION; }
float swingPhase(float t) {
  return STANCE_FRACTION + t * (1.0f - STANCE_FRACTION);
}

// -- Same curves as the simulator, for a 40 mm forward stride --
void testAgainstSimulator() {
  struct Case {
    float t, swingAlong, swingUp, stanceAlong, stanceUp;
  } cases[] = {
      // From the simulator's _bezier_curve and _stance_curve (mm).
      {0.10f, -26.0122f, 5.4477f, 16.0f, -0.6180f},
      {0.25f, -25.7935f, 14.4823f, 10.0f, -1.4142f},
      {0.50f, -4.8340f, 18.8633f, 0.0f, -2.0f},
      {0.75f, 20.4402f, 17.2052f, -10.0f, -1.4142f},
      {0.90f, 25.5381f, 6.6471f, -16.0f, -0.6180f},
  };
  Stride stride = {40, 0, 0};
  for (const Case &c : cases) {
    Vector3 swing =
        footOffset(1, swingPhase(c.t), stride, FOOT_FORWARD, HEIGHT, DEPTH);
    Vector3 stance =
        footOffset(1, stancePhase(c.t), stride, FOOT_FORWARD, HEIGHT, DEPTH);
    printf("t %.2f  swing %8.3f %8.3f   stance %8.3f %8.3f\n", c.t,
           swing.forward, swing.up, stance.forward, stance.up);
    check(near(swing.forward, c.swingAlong) && near(swing.up, c.swingUp),
          "swing should match the simulator");
    check(near(stance.forward, c.stanceAlong) && near(stance.up, c.stanceUp),
          "stance should match the simulator");
  }
}

// -- The foot's path joins up: stance ends where the swing starts, and the
// swing lands where the next stance starts, both on the ground --
void testPathJoinsUp() {
  Stride stride = {40, 10, 5};
  for (int leg = 0; leg < LEG_COUNT; leg++) {
    Vector3 stride1 = footStride(leg, stride, FOOT_FORWARD);
    auto at = [&](float legCycle) {
      // The overall phase that puts this leg at legCycle.
      float phase = fmodf(legCycle - LEG_PHASE_OFFSET[leg] + 1.0f, 1.0f);
      return footOffset(leg, phase, stride, FOOT_FORWARD, HEIGHT, DEPTH);
    };
    Vector3 stanceStart = at(0.0f), stanceEnd = at(STANCE_FRACTION);
    Vector3 swingStart = at(STANCE_FRACTION + 1e-5f), swingEnd = at(0.99999f);
    check(near(stanceStart.forward, stride1.forward / 2, 0.01f) &&
              near(stanceStart.left, stride1.left / 2, 0.01f),
          "stance starts half a stride ahead");
    check(near(stanceEnd.forward, -stride1.forward / 2, 0.01f) &&
              near(stanceEnd.left, -stride1.left / 2, 0.01f),
          "stance ends half a stride behind");
    check(near(swingStart.forward, stanceEnd.forward, 0.05f) &&
              near(swingStart.up, 0.0f, 0.05f),
          "swing starts where stance ends, on the ground");
    check(near(swingEnd.forward, stanceStart.forward, 0.05f) &&
              near(swingEnd.up, 0.0f, 0.05f),
          "swing lands where stance starts, on the ground");
  }
}

// -- Diagonal legs move together; at least two feet are always down --
void testTrotPairs() {
  for (float phase = 0; phase < 1.0f; phase += 0.01f) {
    check(inStance(0, phase) == inStance(3, phase), "fl and rr together");
    check(inStance(1, phase) == inStance(2, phase), "fr and rl together");
    check(inStance(0, phase) || inStance(1, phase), "one pair always down");
  }
  check(allFeetDown(0.1f) && allFeetDown(0.6f), "all feet down twice a cycle");
}

// -- Turning left: the front feet push right and the rear feet left (relative
// to the body, during stance), so the body turns round its centre --
void testTurn() {
  Stride turn = {0, 0, 10};
  Vector3 frontLeft = footStride(0, turn, FOOT_FORWARD);
  Vector3 rearRight = footStride(3, turn, FOOT_FORWARD);
  printf("turn 10 deg: fl stride %.1f %.1f, rr stride %.1f %.1f\n",
         frontLeft.forward, frontLeft.left, rearRight.forward, rearRight.left);
  check(frontLeft.left > 0 && rearRight.left < 0,
        "turning left: front feet stride left, rear feet right");
  check(frontLeft.forward < 0 && rearRight.forward > 0,
        "turning left: left feet stride back, right feet forward");
}

// -- A whole cycle at the largest strides stays within the legs' reach at the
// standing height --
void testReach() {
  FootPosition stand =
      legForward({STAND_ANGLE[0], STAND_ANGLE[1], STAND_ANGLE[2]});
  BodyPose pose = {0, 0, -stand.up, 0, 0, 0};
  Stride strides[] = {
      {60, 0, 0}, {-60, 0, 0}, {0, 30, 0}, {0, 0, 15}, {60, 30, 15}};
  for (const Stride &stride : strides)
    for (float phase = 0; phase < 1.0f; phase += 0.01f)
      for (int leg = 0; leg < LEG_COUNT; leg++) {
        Vector3 ground = groundFoot(leg, stand.forward);
        Vector3 offset =
            footOffset(leg, phase, stride, stand.forward, 30.0f, DEPTH);
        Vector3 foot = {ground.forward + offset.forward,
                        ground.left + offset.left, ground.up + offset.up};
        LegAngles angles;
        check(legInverse(footInLegFrame(leg, pose, foot), angles),
              "largest strides within reach");
      }
}

int main() {
  testAgainstSimulator();
  testPathJoinsUp();
  testTrotPairs();
  testTurn();
  testReach();
  printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n",
         failures);
  return failures ? 1 : 0;
}

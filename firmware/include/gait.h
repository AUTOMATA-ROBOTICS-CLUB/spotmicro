#pragma once

// Trot gait: where each foot is, relative to where it stands, at any moment of
// the step cycle.
//
// Plain C++ (no Arduino code), so it also builds on a PC for testing
// (pc_test/gait_test.cpp).
//
// ---- Step cycle ----
// The cycle runs from phase 0 to 1 and repeats. Diagonal legs (front-left with
// rear-right, front-right with rear-left) move together, half a cycle apart
// from the other pair. Each leg spends STANCE_FRACTION of the cycle on the
// ground and the rest in the air:
//
//   stance  the foot stays planted while the body moves over it, so relative
//           to the body it slides back by the whole stride
//   swing   the foot lifts, swings forward by the stride and lands again
//
// With 3/4 of the cycle on the ground and the pairs half a cycle apart, all
// four feet are down twice per cycle, which is gentle on the MG996Rs.
//
// ---- Stride ----
// How far each planted foot slides back under the body during its stance:
// forward and left in mm, and a turn in degrees (+ = nose turns left). Each
// foot's own stride is the body's, plus the arc it travels round the body
// centre for the turn.
//
// A foot slides one stride in 3/4 of a cycle, and some foot is always planted,
// so without slipping the body moves stride / STANCE_FRACTION = 4/3 of the
// stride per cycle: 80 mm for a 60 mm stride, 20 degrees for a 15 degree turn.
//
// The swing and stance curves are Leika's (walk_state.h), the same ones the
// simulator's gait uses (simulation/reference_gait/firmware_gait.py).

#include <cmath>

#include "body_kinematics.h"

struct Stride {
  float forward; // mm per step cycle
  float left;    // mm per step cycle
  float turn;    // degrees per step cycle, + = nose turns left
};

// Fraction of the cycle each foot is on the ground.
constexpr float STANCE_FRACTION = 0.75f;
// Where each leg's cycle starts: the diagonal pairs half a cycle apart.
constexpr float LEG_PHASE_OFFSET[LEG_COUNT] = {0.5f, 0.0f, 0.0f, 0.5f};

// ---- Swing curve ----
// A Bezier curve through 12 control points (degree 11). Along the stride,
// the points are in half-strides: the foot first pulls back a little past
// where it lifted (-1.5), so it clears the ground before swinging forward,
// and overshoots forward the same way before landing at +1. Up, they are in
// step heights: flat at the ends, so the foot lifts and lands gently.
constexpr int SWING_POINTS = 12;
constexpr float SWING_ALONG[SWING_POINTS] = {-1.0f, -1.4f, -1.5f, -1.5f,
                                             -1.5f, 0.0f,  0.0f,  0.0f,
                                             1.5f,  1.5f,  1.4f,  1.0f};
constexpr float SWING_UP[SWING_POINTS] = {0.0f, 0.0f, 0.9f, 0.9f, 0.9f, 0.9f,
                                          0.9f, 1.1f, 1.1f, 1.1f, 0.0f, 0.0f};

// The Bezier curve through `points` at t (0..1): each point weighted by the
// Bernstein polynomial C(11, i) t^i (1 - t)^(11 - i).
inline float swingCurve(const float points[SWING_POINTS], float t) {
  const int degree = SWING_POINTS - 1;
  float sum = 0.0f;
  float binomial = 1.0f; // C(degree, i), built up term by term
  for (int i = 0; i < SWING_POINTS; i++) {
    sum += binomial * powf(t, i) * powf(1.0f - t, degree - i) * points[i];
    binomial = binomial * (degree - i) / (i + 1);
  }
  return sum;
}

// ---- Feet ----

// Where in its own cycle a leg is (0..1).
inline float legPhase(int leg, float phase) {
  return fmodf(phase + LEG_PHASE_OFFSET[leg], 1.0f);
}

inline bool inStance(int leg, float phase) {
  return legPhase(leg, phase) <= STANCE_FRACTION;
}

inline bool allFeetDown(float phase) {
  for (int leg = 0; leg < LEG_COUNT; leg++)
    if (!inStance(leg, phase))
      return false;
  return true;
}

// The stride of one foot (forward, left; up is 0): the body's stride, plus
// the chord of the arc the foot travels round the body centre when the body
// turns. Turning by `turn`, a foot at (forward, left) from the centre moves
// from +turn/2 to -turn/2 round it, a chord of 2 sin(turn/2) times its
// distance, at right angles to it.
inline Vector3 footStride(int leg, const Stride &stride, float footForward) {
  Vector3 foot = groundFoot(leg, footForward);
  float chord = 2.0f * sinf(stride.turn / DEG_PER_RAD / 2.0f);
  return {stride.forward - chord * foot.left,
          stride.left + chord * foot.forward, 0.0f};
}

// How far a foot is from where it stands (ground frame, mm) at `phase`.
// stepHeight: how high the swing lifts the foot. stepDepth: how far the foot
// presses down in the middle of its stance, which shifts the weight onto it.
inline Vector3 footOffset(int leg, float phase, const Stride &stride,
                          float footForward, float stepHeight,
                          float stepDepth) {
  Vector3 footStrideVector = footStride(leg, stride, footForward);
  float along = 0, up = 0; // along the stride (in strides), up (mm)
  float legCycle = legPhase(leg, phase);
  if (legCycle <= STANCE_FRACTION) {
    // Stance: from half a stride ahead to half a stride behind, in a line.
    float t = legCycle / STANCE_FRACTION;
    along = 0.5f - t;
    bool striding = footStrideVector.forward != 0 || footStrideVector.left != 0;
    up = striding ? -stepDepth * sinf(3.14159265f * t) : 0.0f;
  } else {
    // Swing: back from half a stride behind to half a stride ahead.
    float t = (legCycle - STANCE_FRACTION) / (1.0f - STANCE_FRACTION);
    along = 0.5f * swingCurve(SWING_ALONG, t);
    up = stepHeight * swingCurve(SWING_UP, t);
  }
  return {along * footStrideVector.forward, along * footStrideVector.left, up};
}

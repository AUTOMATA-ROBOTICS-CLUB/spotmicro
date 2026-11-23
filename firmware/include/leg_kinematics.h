#pragma once

// Leg kinematics: foot position <-> joint angles for one leg.
//
// Plain C++ (no Arduino code), so it also builds on a PC for testing
// (pc_test/leg_kinematics_test.cpp).
//
// ---- Leg frame ----
// Every leg uses the same frame, in millimetres:
//   forward  towards the robot's front
//   outward  away from the body (left for the left legs, right for the right)
//   up       up
// The origin is on the hip axis, moved COXA (61 mm) outward into the plane the
// leg swings in. So (0, 0, -150) is the leg hanging straight down (hip at 0)
// with the foot 150 mm below the hip axis. The "foot" is the centre of the
// rounded foot tip; the ground is FOOT_RADIUS (20 mm) lower.
//
// ---- Joint angles ----
// Degrees, the same convention as the calibration (calibrate.cpp):
//   hip    0 = leg straight down, + = foot swings outward
//   femur  0 = upper leg vertical, + = forward, - = back
//   knee   0 = leg straight, + = bent
//
// Front view (looking at the robot from the front, left leg):
//
//        body | hip axis
//             o---- COXA ----+  <- leg plane: the femur and knee
//                            |     swing in this plane
//                            |
//                          foot
//
// Side view (in the leg plane):
//
//        hip axis   o
//                   |  COXA_OFFSET
//        femur axis o
//                    \  FEMUR
//                     \ (femur angle: from vertical)
//              knee    o
//                     /  TIBIA
//                    /   (knee angle: bend away from straight)
//              foot o

#include <cmath>

#include "robot_config.h"

struct FootPosition {
  float forward; // mm
  float outward; // mm
  float up;      // mm
};

struct LegAngles {
  float hip;   // degrees
  float femur; // degrees
  float knee;  // degrees
};

// Leg dimensions in millimetres (robot_config.h has them in metres).
constexpr float COXA_MM = COXA * 1000.0f;
constexpr float COXA_OFFSET_MM = COXA_OFFSET * 1000.0f;
constexpr float FEMUR_MM = FEMUR * 1000.0f;
constexpr float TIBIA_MM = TIBIA * 1000.0f;

constexpr float DEG_PER_RAD = 180.0f / 3.14159265f;

// Foot position -> joint angles. Returns false (and leaves `angles` alone) if
// the leg can't reach the position.
inline bool legInverse(const FootPosition &foot, LegAngles &angles) {
  // -- 1. Hip, from the front view --
  // The foot relative to the hip axis.
  float side = foot.outward + COXA_MM;
  float up = foot.up;
  // The leg plane passes COXA from the hip axis, so the foot's distance along
  // the leg plane from the hip axis is the other side of a right triangle.
  float hipToFootSquared = side * side + up * up;
  if (hipToFootSquared <= COXA_MM * COXA_MM)
    return false;
  float legLength = sqrtf(hipToFootSquared - COXA_MM * COXA_MM);
  // Direction to the foot, measured from straight down, minus where that
  // direction is when the hip is at 0.
  float footDirection = atan2f(side, -up);
  float footDirectionAtZero = atan2f(COXA_MM, legLength);
  float hip = footDirection - footDirectionAtZero;

  // -- 2. Femur and knee, from the side view in the leg plane --
  // The femur axis is COXA_OFFSET down the leg plane from the hip axis.
  float down = legLength - COXA_OFFSET_MM;
  // Straight-line distance from the femur axis to the foot.
  float reach = sqrtf(foot.forward * foot.forward + down * down);
  if (reach > FEMUR_MM + TIBIA_MM || reach < fabsf(FEMUR_MM - TIBIA_MM))
    return false;

  // Law of cosines on the femur-tibia-reach triangle. With the knee straight
  // (0) the reach is FEMUR + TIBIA; bending it shortens the reach.
  float cosKnee = (reach * reach - FEMUR_MM * FEMUR_MM - TIBIA_MM * TIBIA_MM) /
                  (2.0f * FEMUR_MM * TIBIA_MM);
  float knee = acosf(fminf(1.0f, fmaxf(-1.0f, cosKnee)));

  // Point the femur at the foot (angle from vertical, + = forward), then turn
  // it back by the angle the bent knee puts between the femur and that line.
  float footAngle = atan2f(foot.forward, down);
  float kneeOffset =
      atan2f(TIBIA_MM * sinf(knee), FEMUR_MM + TIBIA_MM * cosf(knee));
  float femur = footAngle - kneeOffset;

  angles = {hip * DEG_PER_RAD, femur * DEG_PER_RAD, knee * DEG_PER_RAD};
  return true;
}

// Joint angles -> foot position (the reverse of legInverse).
inline FootPosition legForward(const LegAngles &angles) {
  float hip = angles.hip / DEG_PER_RAD;
  float femur = angles.femur / DEG_PER_RAD;
  float knee = angles.knee / DEG_PER_RAD;

  // Side view: where the foot is in the leg plane. The tibia's direction is
  // the femur's plus the knee bend.
  float down =
      COXA_OFFSET_MM + FEMUR_MM * cosf(femur) + TIBIA_MM * cosf(femur + knee);
  float forward = FEMUR_MM * sinf(femur) + TIBIA_MM * sinf(femur + knee);

  // Front view: the hip turns the leg plane, with the foot COXA out from the
  // hip axis and `down` along the plane.
  float side = COXA_MM * cosf(hip) + down * sinf(hip);
  float up = COXA_MM * sinf(hip) - down * cosf(hip);

  return {forward, side - COXA_MM, up};
}

#pragma once

// Body kinematics: where each foot has to be, in its own leg frame, for the
// body to hold a pose while the feet stay planted on the ground.
//
// Plain C++ (no Arduino code), so it also builds on a PC for testing
// (pc_test/body_kinematics_test.cpp).
//
// ---- Frames ----
// Ground frame, in millimetres, fixed to the ground under the robot:
//   forward  towards the robot's front
//   left     towards its left side
//   up       up, from the foot centres (the ground is FOOT_RADIUS lower)
// Body frame: the same axes carried by the body, with its origin at the
// centre between the four hip axes. At the neutral pose (no shift, no tilt) it
// sits `height` straight above the ground frame's origin.
//
// ---- Body pose ----
// The body moves; the feet stay where they are on the ground. Shifting the
// body forward by 20 mm therefore moves every foot 20 mm back in its leg frame.
//
//   pitch + = nose up            (turn about the left axis)
//   roll  + = right side down    (turn about the forward axis)
//   yaw   + = nose turns left    (turn about the up axis)
//
// The same pitch and roll signs as the GY-87 readout (imu.h).

#include <cmath>

#include "leg_kinematics.h"

struct BodyPose {
  float forward; // mm, body shifted towards its front
  float left;    // mm, body shifted towards its left
  float height;  // mm, hip axes above the foot centres
  float roll;    // degrees, + = right side down
  float pitch;   // degrees, + = nose up
  float yaw;     // degrees, + = nose turns left
};

constexpr int LEG_COUNT = 4;
// Same order as the joints in robot_config.h: leg n has joints 3n (hip),
// 3n + 1 (femur) and 3n + 2 (knee).
constexpr const char *LEG_NAMES[LEG_COUNT] = {"fl", "fr", "rl", "rr"};
// +1 for the front legs, -1 for the rear.
constexpr float LEG_FRONT[LEG_COUNT] = {1, 1, -1, -1};
// +1 for the left legs, -1 for the right: a leg's "outward" points this way
// along the body's left axis.
constexpr float LEG_SIDE[LEG_COUNT] = {1, -1, 1, -1};

constexpr float BODY_L_MM = BODY_L * 1000.0f;
constexpr float BODY_W_MM = BODY_W * 1000.0f;

struct Vector3 {
  float forward, left, up;
};

// Where a leg frame's origin is in the body frame: on the femur axis
// (forward), moved COXA out from the hip axis into the leg plane (sideways),
// at the hip axes' height (up).
inline Vector3 legOrigin(int leg) {
  return {LEG_FRONT[leg] * BODY_L_MM / 2,
          LEG_SIDE[leg] * (BODY_W_MM / 2 + COXA_MM), 0.0f};
}

// Where a foot stands on the ground: under its leg origin at the neutral
// pose, `footForward` mm in front of the femur axis (a little behind it in the
// calibration's standing pose).
inline Vector3 groundFoot(int leg, float footForward) {
  Vector3 origin = legOrigin(leg);
  return {origin.forward + footForward, origin.left, 0.0f};
}

// Turns a ground-frame direction into the body frame: undoes the body's yaw,
// then its pitch, then its roll (the body is turned roll first, then pitch,
// then yaw).
inline Vector3 groundToBody(const Vector3 &v, const BodyPose &pose) {
  float yaw = pose.yaw / DEG_PER_RAD;
  // The pitch turn about the left axis, by the right-hand rule, takes the
  // nose down for a positive angle, so nose-up is the negative turn.
  float pitchTurn = -pose.pitch / DEG_PER_RAD;
  // The roll turn about the forward axis, by the right-hand rule, takes the
  // left side up, which is right side down: the same sign as `roll`.
  float roll = pose.roll / DEG_PER_RAD;

  // Undo yaw: turn by -yaw about up.
  float forward1 = cosf(yaw) * v.forward + sinf(yaw) * v.left;
  float left1 = -sinf(yaw) * v.forward + cosf(yaw) * v.left;
  float up1 = v.up;
  // Undo pitch: turn by -pitchTurn about left.
  float forward2 = cosf(pitchTurn) * forward1 - sinf(pitchTurn) * up1;
  float left2 = left1;
  float up2 = sinf(pitchTurn) * forward1 + cosf(pitchTurn) * up1;
  // Undo roll: turn by -roll about forward.
  float forward3 = forward2;
  float left3 = cosf(roll) * left2 + sinf(roll) * up2;
  float up3 = -sinf(roll) * left2 + cosf(roll) * up2;
  return {forward3, left3, up3};
}

// The foot position, in the leg frame, for a foot at `foot` (ground frame)
// with the body in `pose`.
inline FootPosition footInLegFrame(int leg, const BodyPose &pose,
                                   const Vector3 &foot) {
  // From the body centre to the foot, in the ground frame...
  Vector3 bodyToFoot = {foot.forward - pose.forward, foot.left - pose.left,
                        foot.up - pose.height};
  // ...then in the body frame, then from the leg origin.
  Vector3 inBody = groundToBody(bodyToFoot, pose);
  Vector3 origin = legOrigin(leg);
  return {inBody.forward - origin.forward,
          LEG_SIDE[leg] * (inBody.left - origin.left), inBody.up - origin.up};
}

// The foot position, in the leg frame, that puts the body in `pose` with the
// foot standing at groundFoot(leg, footForward).
inline FootPosition footForPose(int leg, const BodyPose &pose,
                                float footForward) {
  return footInLegFrame(leg, pose, groundFoot(leg, footForward));
}

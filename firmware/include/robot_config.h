#pragma once

#include <cstdint>

// ---- Wiring (ESP32-S3 WROOM camera board) -----------------------------------
#ifndef SDA_PIN
#define SDA_PIN 21
#endif
#ifndef SCL_PIN
#define SCL_PIN 47
#endif
// GY-87 IMU on its own I2C bus (Wire1). Not on GPIO 4-13 or 15-18: those are
// the camera's pins (underlined on the board), and the plugged-in camera
// holds them.
#ifndef IMU_SDA_PIN
#define IMU_SDA_PIN 41
#endif
#ifndef IMU_SCL_PIN
#define IMU_SCL_PIN 42
#endif

// ---- PCA9685 servo driver ---------------------------------------------------
// Default address (A0-A5 pads not bridged).
constexpr uint8_t PCA9685_ADDR = 0x40;
// Typical real oscillator of cheap boards.
constexpr uint32_t PCA9685_OSC_HZ = 27000000;
// 50 Hz = 20 ms frame, standard for MG996R.
constexpr float SERVO_FREQ_HZ = 50.0f;
// Robot servos (joints), normally on channels 0-11.
constexpr int SERVO_COUNT = 12;
// 12-15 are spare (testing, or re-mapping a bad channel).
constexpr int PCA_CHANNELS = 16;

// Pulse values are in PCA9685 ticks: 4096 per 20 ms frame, so 1 tick = 4.88 us.
// PWM_MIN set to 70 (2026-12-08): the RR femur needs ~90 ticks for full-stride
// walking and ~78 for a 20 deg tilt (centre 287, femur far back), so 100 would
// refuse those; every other servo stays above ~104.
constexpr uint16_t PWM_MIN = 70;     // ~0.34 ms
constexpr uint16_t PWM_MAX = 600;    // ~2.93 ms
constexpr uint16_t PWM_CENTER = 306; // ~1.49 ms, nominal servo centre

inline float ticksToMicros(uint16_t ticks) {
  return ticks * (1000000.0f / SERVO_FREQ_HZ) / 4096.0f;
}

// ---- GY-87 IMU (MPU6050 + HMC5883L + BMP180) --------------------------------
// MPU6050 address with its AD0 pin low, as wired on the GY-87.
constexpr uint8_t MPU6050_ADDR = 0x68;
// How the board is mounted: flat, with its X arrow pointing this many degrees
// from the robot's forward direction towards its left (0 = X forward, 90 =
// left, 180 = back, 270 = right), and components up or down. Small mounting
// tilts don't matter, the 'i0' zero in calibrate removes them.
// Ours (checked 2026-12-07): components down, X arrow to the left. With 0 and
// components up, tipping the robot left read as "front lower".
constexpr float IMU_YAW_DEG = 90.0f;
constexpr bool IMU_UPSIDE_DOWN = true;

// Joint order (index 0-11): each leg is shoulder (hip), upper leg (femur),
// lower leg (knee). Each joint's PCA9685 channel is in DEFAULT_CAL below: the
// left legs are on channels 3-5 (front) and 9-11 (rear), the right legs on 0-2
// and 6-8. To use a spare channel, change it there.
constexpr const char *SERVO_NAMES[SERVO_COUNT] = {
    "FL hip", "FL femur", "FL knee", //
    "FR hip", "FR femur", "FR knee", //
    "RL hip", "RL femur", "RL knee", //
    "RR hip", "RR femur", "RR knee",
};

// ---- Servo calibration (step 3) ---------------------------------------------
// Reference pose: hips with the leg straight down, upper legs vertical, knees
// bent at a right angle. Each of these is easy to check by eye or with a set
// square. A joint's centre pulse puts it in this pose, so these values stay
// fixed: the calibration table is relative to them. Joint angles use the IK
// convention: hip 0 = leg straight down, femur 0 = vertical (negative = back),
// knee 0 = straight (positive = bent).
constexpr float REF_ANGLE[3] = {0.0f, 0.0f, 90.0f}; // hip, femur, knee (deg)
// Standing pose: upper legs 58 deg back, knees bent 107 deg (the leg IK at
// ~148 mm hip -> foot centre; the measured Kubina legs give -55/106 there).
constexpr float STAND_ANGLE[3] = {0.0f, -58.0f, 107.0f};
// Rest pose: body lowered to the minimum height (99 mm hip -> foot centre, as
// Leika's rest state).
constexpr float REST_ANGLE[3] = {0.0f, -76.0f, 136.0f};
// Joint speed for pose changes, so the body doesn't drop.
constexpr float MOVE_DEG_PER_S = 40.0f;

struct ServoCal {
  uint8_t channel;   // PCA9685 output
  uint16_t center;   // pulse (ticks) at the reference pose
  int8_t dir;        // +1: a bigger angle needs a bigger pulse, -1: smaller
  float ticksPerDeg; // ~2.2 for MG996R at 50 Hz
};

// Reference pose measured by hand with servo_tool (2026-11-19, after the RR
// knee servo was replaced); rear femurs moved 22 deg back (2026-11-30) so the
// rear feet sit under their shoulders at the standing pose, like the front
// ones. FL hip, FL femur and RR hip adjusted by eye at the standing pose
// (2026-12-03). Directions and scales from the earlier calibration
// (2026-11-13). Left and right swapped on 2026-12-07: the legs on channels
// 0-2 and 6-8 are on the robot's right, not its left; each servo kept its
// centre and direction. A table saved to flash overrides this one.
constexpr ServoCal DEFAULT_CAL[SERVO_COUNT] = {
    {3, 472, -1, 2.2f}, {4, 322, -1, 2.2f},  {5, 205, -1, 2.2f},  // FL
    {0, 306, 1, 2.2f},  {1, 300, 1, 2.2f},   {2, 390, 1, 2.2f},   // FR
    {9, 345, 1, 2.2f},  {10, 328, -1, 2.2f}, {11, 225, -1, 2.2f}, // RL
    {6, 332, -1, 2.2f}, {7, 287, 1, 2.2f},   {8, 390, 1, 2.2f},   // RR
};

// ---- Leg geometry (Kubina's SpotMicroESP32 + robjk shoulders, metres) -------
// Used from step 4 (leg IK) on. Measured in Kubina's assembled model, see
// simulation/README.md.
constexpr float COXA = 0.0609f;        // hip axis -> leg plane, sideways
constexpr float COXA_OFFSET = 0.010f;  // hip axis -> femur axis, down
constexpr float FEMUR = 0.111f;        // femur axis -> knee axis
constexpr float TIBIA = 0.118f;        // knee axis -> foot-tip arc centre
constexpr float FOOT_RADIUS = 0.0199f; // foot-tip arc centre -> ground
constexpr float BODY_L = 0.2059f;      // front <-> rear femur axes
constexpr float BODY_W = 0.078f;       // left <-> right hip axes

#pragma once

// GY-87 IMU: body tilt from the MPU6050's accelerometer. Standing still, the
// only acceleration it feels is gravity, so the direction of that vector says
// which way is down and how far the body leans. The zero (the reading with the
// body level) is saved in flash so it survives a reboot. The GY-87 has its own
// I2C bus (Wire1, IMU_SDA_PIN / IMU_SCL_PIN), apart from the PCA9685's.

#include <Preferences.h>
#include <Wire.h>

#include "robot_config.h"

// Body tilt in degrees. Pitch + = nose up, roll + = right side down.
struct Tilt {
  float pitch;
  float roll;
};

// MPU6050 registers.
constexpr uint8_t MPU_LOWPASS = 0x1A;        // digital low-pass filter
constexpr uint8_t MPU_ACCEL_RANGE = 0x1C;    // full scale
constexpr uint8_t MPU_ACCEL_X = 0x3B;        // X, Y, Z: 16-bit big-endian each
constexpr uint8_t MPU_POWER = 0x6B;          // sleep bit, clock source
constexpr float MPU_COUNTS_PER_G = 16384.0f; // at the +-2 g range

inline void mpuWrite(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  Wire1.endTransmission();
}

// Wakes the MPU6050 and sets it up for slow, smooth readings. Returns false if
// it doesn't answer.
inline bool imuBegin() {
  Wire1.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire1.beginTransmission(MPU6050_ADDR);
  if (Wire1.endTransmission() != 0)
    return false;
  mpuWrite(MPU_POWER, 0x01);       // awake, clock from the X gyro (stabler)
  mpuWrite(MPU_ACCEL_RANGE, 0x00); // +-2 g: finest steps, plenty for tilt
  mpuWrite(MPU_LOWPASS, 0x06);     // 5 Hz: filters out servo vibration
  delay(50);
  return true;
}

// Gravity in g along the robot's forward, left and up directions.
struct Gravity {
  float forward, left, up;
};

inline Gravity readGravity() {
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write(MPU_ACCEL_X);
  Wire1.endTransmission(false);
  Wire1.requestFrom(MPU6050_ADDR, (uint8_t)6);
  float chip[3];
  for (float &axis : chip) {
    int16_t raw = Wire1.read() << 8;
    raw |= Wire1.read();
    axis = raw / MPU_COUNTS_PER_G;
  }
  // Upside down, the board is turned over about its X axis, so its Y and Z
  // point the other way: flip them back.
  if (IMU_UPSIDE_DOWN) {
    chip[1] = -chip[1];
    chip[2] = -chip[2];
  }
  // The chip's X and Y are turned IMU_YAW_DEG from the robot's forward and
  // left, so rotate them back by that angle.
  float yaw = IMU_YAW_DEG * DEG_TO_RAD;
  return {chip[0] * cosf(yaw) - chip[1] * sinf(yaw),
          chip[0] * sinf(yaw) + chip[1] * cosf(yaw), chip[2]};
}

// Tilt averaged over samples readings, 2 ms apart, before the zero is taken
// off. Lying level, the accelerometer reads (0, 0, 1 g). Nose up tips the
// forward axis up, so part of gravity shows on it: pitch = atan(forward / the
// rest). Right side down tips the left axis up in the same way: roll =
// atan(left / up).
inline Tilt readRawTilt(int samples = 1) {
  Gravity sum = {};
  for (int i = 0; i < samples; i++) {
    Gravity g = readGravity();
    sum.forward += g.forward;
    sum.left += g.left;
    sum.up += g.up;
    if (samples > 1)
      delay(2);
  }
  float pitch =
      atan2f(sum.forward, sqrtf(sum.left * sum.left + sum.up * sum.up));
  float roll = atan2f(sum.left, sum.up);
  return {float(pitch * RAD_TO_DEG), float(roll * RAD_TO_DEG)};
}

inline Tilt loadImuZero() {
  Preferences prefs;
  prefs.begin("imu", true);
  Tilt zero = {prefs.getFloat("pitch0", 0.0f), prefs.getFloat("roll0", 0.0f)};
  prefs.end();
  return zero;
}

inline void saveImuZero(const Tilt &zero) {
  Preferences prefs;
  prefs.begin("imu", false);
  prefs.putFloat("pitch0", zero.pitch);
  prefs.putFloat("roll0", zero.roll);
  prefs.end();
}

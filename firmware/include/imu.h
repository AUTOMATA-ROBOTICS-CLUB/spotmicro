#pragma once

// GY-87 IMU: body tilt from the MPU6050. Standing still, the only acceleration
// its accelerometer feels is gravity, so the direction of that vector says
// which way is down and how far the body leans. Moving, the body's own
// accelerations (rocking with the steps) throw that off, so TiltFilter below
// adds the gyro, which measures how fast the body turns. The zero (the reading
// with the body level) is saved in flash so it survives a reboot. The GY-87
// has its own I2C bus (Wire1, IMU_SDA_PIN / IMU_SCL_PIN), apart from the
// PCA9685's.

#include <Preferences.h>
#include <Wire.h>

#include "robot_config.h"

// Body tilt in degrees. Pitch + = nose up, roll + = right side down.
struct Tilt {
  float pitch;
  float roll;
};

// MPU6050 registers.
constexpr uint8_t MPU_LOWPASS = 0x1A;     // digital low-pass filter
constexpr uint8_t MPU_GYRO_RANGE = 0x1B;  // full scale
constexpr uint8_t MPU_ACCEL_RANGE = 0x1C; // full scale
// Accelerometer X, Y, Z, temperature, gyro X, Y, Z: 16-bit big-endian each.
constexpr uint8_t MPU_ACCEL_X = 0x3B;
constexpr uint8_t MPU_POWER = 0x6B;            // sleep bit, clock source
constexpr float MPU_COUNTS_PER_G = 16384.0f;   // at the +-2 g range
constexpr float MPU_COUNTS_PER_DEG_S = 131.0f; // at the +-250 deg/s range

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
  mpuWrite(MPU_GYRO_RANGE, 0x00);  // +-250 deg/s: finest steps
  mpuWrite(MPU_LOWPASS, 0x06);     // 5 Hz: filters out servo vibration
  delay(50);
  return true;
}

// A reading along (or, for the gyro, about) the robot's forward, left and up
// directions.
struct Axes {
  float forward, left, up;
};
// Gravity in g, and how fast the body turns about each axis in deg/s (by the
// right-hand rule: + about forward = right side going down, + about left =
// nose going down, + about up = nose turning left).
using Gravity = Axes;
using Rotation = Axes;

// The chip's X, Y, Z turned into the robot's directions.
inline Axes chipToRobot(float x, float y, float z) {
  // Upside down, the board is turned over about its X axis, so its Y and Z
  // point the other way: flip them back.
  if (IMU_UPSIDE_DOWN) {
    y = -y;
    z = -z;
  }
  // The chip's X and Y are turned IMU_YAW_DEG from the robot's forward and
  // left, so rotate them back by that angle.
  float yaw = IMU_YAW_DEG * DEG_TO_RAD;
  return {x * cosf(yaw) - y * sinf(yaw), x * sinf(yaw) + y * cosf(yaw), z};
}

struct Motion {
  Gravity gravity;
  Rotation rotation;
};

// Accelerometer and gyro, read together.
inline Motion readMotion() {
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write(MPU_ACCEL_X);
  Wire1.endTransmission(false);
  Wire1.requestFrom(MPU6050_ADDR, (uint8_t)14);
  float raw[7]; // accel X, Y, Z, temperature, gyro X, Y, Z
  for (float &value : raw) {
    int16_t counts = Wire1.read() << 8;
    counts |= Wire1.read();
    value = counts;
  }
  const float g = MPU_COUNTS_PER_G, degS = MPU_COUNTS_PER_DEG_S;
  return {chipToRobot(raw[0] / g, raw[1] / g, raw[2] / g),
          chipToRobot(raw[4] / degS, raw[5] / degS, raw[6] / degS)};
}

inline Gravity readGravity() { return readMotion().gravity; }

// The tilt that `gravity` shows. Lying level, the accelerometer reads (0, 0,
// 1 g). Nose up tips the forward axis up, so part of gravity shows on it:
// pitch = atan(forward / the rest). Right side down tips the left axis up in
// the same way: roll = atan(left / up).
inline Tilt tiltFromGravity(const Gravity &gravity) {
  float pitch = atan2f(gravity.forward, sqrtf(gravity.left * gravity.left +
                                              gravity.up * gravity.up));
  float roll = atan2f(gravity.left, gravity.up);
  return {float(pitch * RAD_TO_DEG), float(roll * RAD_TO_DEG)};
}

// Tilt from the accelerometer, averaged over samples readings 2 ms apart,
// before the zero is taken off.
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
  return tiltFromGravity(sum);
}

// What the gyro reads while the body is still, averaged over samples readings
// 2 ms apart. Every gyro reads a little off zero; this is taken off its
// readings.
inline Rotation measureGyroBias(int samples = 200) {
  Rotation sum = {};
  for (int i = 0; i < samples; i++) {
    Rotation r = readMotion().rotation;
    sum.forward += r.forward;
    sum.left += r.left;
    sum.up += r.up;
    delay(2);
  }
  return {sum.forward / samples, sum.left / samples, sum.up / samples};
}

// How long the accelerometer takes to pull TiltFilter's estimate most of the
// way to its own reading. Longer: the rocking of the steps averages out
// better, but gyro drift is corrected more slowly.
constexpr float TILT_FILTER_SECONDS = 2.0f;

// Body tilt that stays right while the robot moves (a complementary filter).
// The gyro follows quick turns and isn't thrown off by the body accelerating,
// but adding up its rates slowly drifts; the accelerometer never drifts, but
// is thrown off by every acceleration. So each update the estimate turns by
// what the gyro measured, then moves a small fraction of the way towards the
// accelerometer's tilt: over a few seconds the accelerometer cancels the
// drift, and its quick errors (rocking) mostly average out.
struct TiltFilter {
  Tilt tilt = {0, 0};      // before the zero is taken off
  Tilt accelTilt = {0, 0}; // the accelerometer's tilt at the last update
  Rotation gyroBias = {0, 0, 0};
  bool started = false;

  // One update, `seconds` after the last.
  void update(float seconds) {
    Motion motion = readMotion();
    accelTilt = tiltFromGravity(motion.gravity);
    if (!started) {
      tilt = accelTilt;
      started = true;
      return;
    }
    // Nose up is a turn about the left axis that takes forward towards up,
    // which is negative by the right-hand rule; right side down is a positive
    // turn about the forward axis.
    float pitchRate = -(motion.rotation.left - gyroBias.left);
    float rollRate = motion.rotation.forward - gyroBias.forward;
    tilt.pitch += pitchRate * seconds;
    tilt.roll += rollRate * seconds;
    // The fraction of the way to go towards the accelerometer's tilt.
    float pull = seconds / (TILT_FILTER_SECONDS + seconds);
    tilt.pitch += pull * remainderf(accelTilt.pitch - tilt.pitch, 360.0f);
    tilt.roll += pull * remainderf(accelTilt.roll - tilt.roll, 360.0f);
  }
};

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

// `raw` less the zero taken with the body level ('i0'), brought back to
// -180..180 deg (a reading near +-180, as from a board whose IMU_UPSIDE_DOWN
// is wrong, can wrap from +179 to -179).
inline Tilt lessZero(const Tilt &raw, const Tilt &zero) {
  return {remainderf(raw.pitch - zero.pitch, 360.0f),
          remainderf(raw.roll - zero.roll, 360.0f)};
}

// The body's tilt now, from the accelerometer alone (right when still).
inline Tilt readTilt(const Tilt &zero, int samples = 1) {
  return lessZero(readRawTilt(samples), zero);
}

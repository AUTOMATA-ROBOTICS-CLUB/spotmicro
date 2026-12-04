#pragma once

// Servo calibration table: saved in flash (Preferences) by the calibrate step,
// read by later steps.

#include <Preferences.h>

#include "robot_config.h"

// Bump when ServoCal changes, so old flash data is ignored.
// 2: centres are at the hip 0 / femur 0 / knee 90 pose, no longer standing.
constexpr uint32_t CAL_VERSION = 2;

// Fingerprint of DEFAULT_CAL (FNV-1a hash over every field), saved next to the
// table. When DEFAULT_CAL is edited in the code, the fingerprint no longer
// matches, so the new defaults load instead of the older table in flash.
inline uint32_t defaultCalFingerprint() {
  uint32_t hash = 2166136261u;
  auto mix = [&hash](const void *data, size_t size) {
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < size; i++)
      hash = (hash ^ bytes[i]) * 16777619u;
  };
  for (const ServoCal &c : DEFAULT_CAL) {
    mix(&c.channel, sizeof(c.channel));
    mix(&c.center, sizeof(c.center));
    mix(&c.dir, sizeof(c.dir));
    mix(&c.ticksPerDeg, sizeof(c.ticksPerDeg));
  }
  return hash;
}

// Loads the saved table into cal; falls back to DEFAULT_CAL. Returns true if
// flash had one saved from the current DEFAULT_CAL.
inline bool loadCal(ServoCal cal[SERVO_COUNT]) {
  Preferences prefs;
  prefs.begin("servocal", true);
  bool ok = prefs.getUInt("version", 0) == CAL_VERSION &&
            prefs.getUInt("defaults", 0) == defaultCalFingerprint() &&
            prefs.getBytesLength("table") == sizeof(ServoCal) * SERVO_COUNT;
  if (ok)
    prefs.getBytes("table", cal, sizeof(ServoCal) * SERVO_COUNT);
  prefs.end();
  if (!ok)
    memcpy(cal, DEFAULT_CAL, sizeof(DEFAULT_CAL));
  return ok;
}

// Saves the table, then reads it back. Returns true if flash now holds exactly
// this table.
inline bool saveCal(const ServoCal cal[SERVO_COUNT]) {
  Preferences prefs;
  if (!prefs.begin("servocal", false))
    return false;
  prefs.putBytes("table", cal, sizeof(ServoCal) * SERVO_COUNT);
  prefs.putUInt("version", CAL_VERSION);
  prefs.putUInt("defaults", defaultCalFingerprint());
  prefs.end();
  ServoCal check[SERVO_COUNT];
  return loadCal(check) && memcmp(check, cal, sizeof(check)) == 0;
}

inline float refAngle(int joint) { return REF_ANGLE[joint % 3]; }

// Joint angle (degrees, IK convention) -> pulse in ticks, before clamping to
// PWM_MIN..PWM_MAX.
inline float angleToTicks(const ServoCal &c, int joint, float deg) {
  return c.center + c.dir * c.ticksPerDeg * (deg - refAngle(joint));
}

inline float ticksToAngle(const ServoCal &c, int joint, float ticks) {
  return refAngle(joint) + (ticks - c.center) / (c.dir * c.ticksPerDeg);
}

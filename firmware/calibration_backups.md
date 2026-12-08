# Calibration backups

Copies of the servo table saved in the ESP32's flash (calibrate `w`). To restore one, paste its
`DEFAULT_CAL` block into `include/robot_config.h`, flash `calibrate`, send `x` (load the defaults)
and `w` (save them to flash).

## 2026-12-07: left and right swapped

Not a new calibration: the legs on channels 0-2 and 6-8, called FL and RL until now, are on the
robot's right. `DEFAULT_CAL` now names them FR and RR (and channels 3-5 / 9-11 FL / RL), each servo
keeping its centre and direction. The table before the swap (commit ad35d13):

```cpp
constexpr ServoCal DEFAULT_CAL[SERVO_COUNT] = {
    {0, 306, 1, 2.2f},  {1, 300, 1, 2.2f},   {2, 390, 1, 2.2f},   // FL
    {3, 472, -1, 2.2f}, {4, 322, -1, 2.2f},  {5, 205, -1, 2.2f},  // FR
    {6, 332, -1, 2.2f}, {7, 287, 1, 2.2f},   {8, 390, 1, 2.2f},   // RL
    {9, 345, 1, 2.2f},  {10, 328, -1, 2.2f}, {11, 225, -1, 2.2f}, // RR
};
```

The leg names in the entries below are the old ones (FL there = FR now, and so on).

## 2026-12-03

Saved with `w`, read back OK. Same centres as `DEFAULT_CAL` in commit 2fcca8a (rear femurs 287/328).
The joints were then tuned by eye with `g` at the standing pose; those angles went into the centres
of the next `DEFAULT_CAL` (FR hip 472, FR femur 322, RL hip 332).

```cpp
constexpr ServoCal DEFAULT_CAL[SERVO_COUNT] = {
    {0, 306, 1, 2.2f},  {1, 300, 1, 2.2f},   {2, 390, 1, 2.2f},   // FL
    {3, 465, -1, 2.2f}, {4, 340, -1, 2.2f},  {5, 205, -1, 2.2f},  // FR
    {6, 325, -1, 2.2f}, {7, 287, 1, 2.2f},   {8, 390, 1, 2.2f},   // RL
    {9, 345, 1, 2.2f},  {10, 328, -1, 2.2f}, {11, 225, -1, 2.2f}, // RR
};
```

Joint angles the robot was holding when it was saved:

| Leg | hip | femur | knee |
|---|---|---|---|
| FL | 0 | −58 | 107 |
| FR | −3 | −50 | 107 |
| RL | −3 | −58 | 107 |
| RR | 0 | −58 | 107 |

## 2026-11-30

Saved with `w`, read back OK. Same centres as `DEFAULT_CAL` in commit 24a539d.

```cpp
constexpr ServoCal DEFAULT_CAL[SERVO_COUNT] = {
    {0, 306, 1, 2.2f},  {1, 300, 1, 2.2f},   {2, 390, 1, 2.2f},   // FL
    {3, 465, -1, 2.2f}, {4, 340, -1, 2.2f},  {5, 205, -1, 2.2f},  // FR
    {6, 325, -1, 2.2f}, {7, 335, 1, 2.2f},   {8, 390, 1, 2.2f},   // RL
    {9, 345, 1, 2.2f},  {10, 280, -1, 2.2f}, {11, 225, -1, 2.2f}, // RR
};
```

Joint angles the robot was holding when it was saved (set with `g`; `w` does not save these):

| Leg | hip | femur | knee |
|---|---|---|---|
| FL | 0 | −40 | 90 |
| FR | 0 | −30 | 95 |
| RL | −5 | −58 | 90 |
| RR | 0 | −60 | 90 |

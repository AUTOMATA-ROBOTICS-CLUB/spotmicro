#pragma once
// calibrate's keys for the WiFi link (wifi.h): what each key from the Linux
// client (src/pc_controller.cpp) does. Keyboard letters run the calibrate
// command of the same letter.
//
// Include this AFTER handle() and `selected` are defined.

// Select the previous/next joint (wraps around).
static void stepJoint(int delta) {
  int j;
  if (selected < 0)
    j = delta > 0 ? 0 : SERVO_COUNT - 1;
  else
    j = (selected + delta + SERVO_COUNT) % SERVO_COUNT;
  handle("j " + String(j));
}

// Linux evdev key codes (EV_KEY). Keyboard letters run the calibrate command
// of the same letter; the DualSense sends its shoulder and menu buttons, and
// its d-pad as the arrow keys.
void onKey(int32_t code) {
  switch (code) {
  // ---- Keyboard ----
  // H -> stand
  case 35:
    handle("h");
    break;
  // Z -> rest
  case 44:
    handle("z");
    break;
  // A -> select all joints
  case 30:
    handle("a");
    break;
  // Left -> previous joint
  case 105:
    stepJoint(-1);
    break;
  // Right -> next joint
  case 106:
    stepJoint(+1);
    break;
  // + (= key or keypad +) or Up -> nudge centre +1
  case 13:
  case 78:
  case 103:
    handle("+");
    break;
  // - (- key or keypad -) or Down -> nudge centre -1
  case 12:
  case 74:
  case 108:
    handle("-");
    break;
  // Page Up -> nudge centre +10
  case 104:
    handle("++");
    break;
  // Page Down -> nudge centre -10
  case 109:
    handle("--");
    break;
  // D -> flip direction
  case 32:
    handle("d");
    break;
  // L -> list the table
  case 38:
    handle("l");
    break;
  // W -> write to flash
  case 17:
    handle("w");
    break;
  // R -> reload from flash
  case 19:
    handle("r");
    break;
  // X -> reset to DEFAULT_CAL in robot_config.h
  case 45:
    handle("x");
    break;
  // O -> outputs off
  case 24:
    handle("o");
    break;
  // / (the ? key) -> help
  case 53:
    handle("?");
    break;

  // ---- DualSense ----
  // L1 -> previous joint
  case 310:
    stepJoint(-1);
    break;
  // R1 -> next joint
  case 311:
    stepJoint(+1);
    break;
  // L2 -> nudge centre -1
  case 312:
    handle("-");
    break;
  // R2 -> nudge centre +1
  case 313:
    handle("+");
    break;
  // Create -> flip direction
  case 314:
    handle("d");
    break;
  // Options -> save to flash
  case 315:
    handle("w");
    break;
  default:
    Serial.printf("unmapped key %ld\n", (long)code);
    break;
  }
}

// The gamepad's sticks walk the robot; calibrate doesn't walk.
void onStride(float, float, float) {}

#pragma once
// WiFi link: the robot runs its own access point, and a UDP port takes
// packets from the Linux client (src/pc_controller.cpp):
//   - a key press: 4 bytes, the big-endian evdev key code;
//   - a gamepad's sticks: the text "stride <fwd> <left> <turn>" (mm, mm,
//     degrees per step cycle), repeated every 100 ms while a stick is pushed.
// Each program says what these do by defining
//   void onKey(int32_t code);
void onStride(float forward, float left, float turn);
//   void onStride(float forward, float left, float turn);
// (calibrate_keys.h for calibrate, robot.cpp for robot).

#include <WiFi.h>
#include <WiFiUdp.h>

static const char *AP_SSID = "RobotController";
static const char *AP_PASS = "Eojd39tf!";
static const uint16_t UDP_PORT = 4210;

static WiFiUDP udp;

void onKey(int32_t code);
void onStride(float forward, float left, float turn);

static void udpBegin() {
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS)) {
    Serial.println("WiFi AP failed to start");
    return;
  }
  udp.begin(UDP_PORT);
  Serial.printf("WiFi AP '%s' up, UDP on %s:%u\n", AP_SSID,
                WiFi.softAPIP().toString().c_str(), UDP_PORT);
}

static void udpLoop() {
  while (int size = udp.parsePacket()) {
    char packet[64];
    // Ignore anything too long to be ours (scans and other noise).
    if (size >= (int)sizeof(packet)) {
      udp.clear();
      continue;
    }
    if (udp.read((uint8_t *)packet, size) != size)
      continue;
    packet[size] = '\0';
    float forward, left, turn;
    if (size == 4) {
      const uint8_t *b = (const uint8_t *)packet;
      onKey(((int32_t)b[0] << 24) | ((int32_t)b[1] << 16) |
            ((int32_t)b[2] << 8) | b[3]);
    } else if (sscanf(packet, "stride %f %f %f", &forward, &left, &turn) == 3) {
      onStride(forward, left, turn);
    }
  }
}

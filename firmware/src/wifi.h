#pragma once
// WiFi link: the robot runs its own access point, and a UDP port takes key
// presses from the Linux client (src/pc_controller.cpp) as 4-byte big-endian
// evdev key codes. Each program says what a key does by defining
//   void onKey(int32_t code);
// (calibrate_keys.h for calibrate, stand.cpp for stand).

#include <WiFi.h>
#include <WiFiUdp.h>

static const char *AP_SSID = "RobotController";
static const char *AP_PASS = "Eojd39tf!";
static const uint16_t UDP_PORT = 4210;

static WiFiUDP udp;

void onKey(int32_t code);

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
    // Ignore anything that is not one key code (scans and other noise).
    if (size != 4) {
      udp.clear();
      continue;
    }
    uint8_t b[4];
    if (udp.read(b, 4) != 4)
      continue;
    int32_t code = ((int32_t)b[0] << 24) | ((int32_t)b[1] << 16) |
                   ((int32_t)b[2] << 8) | b[3];
    onKey(code);
  }
}

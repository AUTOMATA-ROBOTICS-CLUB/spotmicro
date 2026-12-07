// Step 1: check the I2C wiring. Lists every device on both buses and names the
// ones this robot uses. Expect at least the PCA9685 at 0x40 on the servo bus,
// and the GY-87's MPU6050 at 0x68 on the IMU bus. Open the serial monitor at
// 115200 baud.

#include <Arduino.h>
#include <Wire.h>

#include "robot_config.h"

struct KnownDevice {
  uint8_t addr;
  const char *name;
};

const KnownDevice KNOWN[] = {
    {0x40, "PCA9685 servo driver"},
    {0x70, "PCA9685 all-call address"},
    {0x68, "MPU6050 IMU (GY-87)"},
    {0x69, "MPU6050 IMU with AD0 high (code expects 0x68)"},
    {0x1E, "HMC5883L magnetometer (GY-87)"},
    {0x0D, "QMC5883L magnetometer"},
    {0x77, "BMP180 barometer (GY-87)"},
    {0x28, "BNO055 IMU"},
    {0x29, "BNO055 IMU (alt)"},
    {0x3C, "SSD1306 OLED"},
    {0x73, "PAJ7620U2 gesture sensor"},
};

const char *deviceName(uint8_t addr) {
  for (const auto &d : KNOWN)
    if (d.addr == addr)
      return d.name;
  return "unknown";
}

// Lists the devices on one bus. Returns how many answered; sets seen if
// wanted answered.
int scanBus(TwoWire &bus, const char *name, int sda, int scl, uint8_t wanted,
            bool &seen) {
  Serial.printf("\nScanning the %s bus (SDA=%d, SCL=%d)...\n", name, sda, scl);
  int found = 0;
  seen = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    bus.beginTransmission(addr);
    if (bus.endTransmission() == 0) {
      Serial.printf("  0x%02X  %s\n", addr, deviceName(addr));
      found++;
      seen |= addr == wanted;
    }
  }
  return found;
}

void scan() {
  bool pca, mpu;
  int found = scanBus(Wire, "servo", SDA_PIN, SCL_PIN, PCA9685_ADDR, pca);
  if (found == 0) {
    Serial.println("  nothing found: check SDA/SCL (not swapped?), 3V3 and GND "
                   "to the PCA9685");
  } else if (!pca) {
    Serial.println(
        "  PCA9685 not at 0x40: check its address pads (A0-A5) and wiring");
  } else {
    Serial.println("  PCA9685 OK - go on to step 2 (servo_tool)");
  }

  found = scanBus(Wire1, "IMU", IMU_SDA_PIN, IMU_SCL_PIN, MPU6050_ADDR, mpu);
  if (mpu) {
    Serial.println("  GY-87 OK");
  } else if (found == 0) {
    // Nothing at all: try the two pins the other way round.
    Wire1.end();
    Wire1.begin(IMU_SCL_PIN, IMU_SDA_PIN);
    if (scanBus(Wire1, "IMU bus, pins swapped", IMU_SCL_PIN, IMU_SDA_PIN,
                MPU6050_ADDR, mpu) > 0)
      Serial.println("  SDA and SCL are the other way round: swap "
                     "IMU_SDA_PIN and IMU_SCL_PIN in robot_config.h");
    else
      Serial.printf("  nothing either way: check the GY-87's VCC and GND, "
                    "and that its SDA/SCL go to GPIO%d/%d\n",
                    IMU_SDA_PIN, IMU_SCL_PIN);
    Wire1.end();
    Wire1.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500); // give the serial monitor time to connect
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire1.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire1.setClock(100000);
}

void loop() {
  scan();
  delay(3000);
}

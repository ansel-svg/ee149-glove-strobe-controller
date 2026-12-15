// MPU-6050 (GY-521) bring-up test for ESP32. No library needed, just Wire.
// Open Serial Monitor at 115200 baud.
//
// Wiring (ESP32 Feather / DevKit default I2C):
//   GY-521 VCC -> 3V3     GY-521 GND -> GND
//   GY-521 SDA -> GPIO21  GY-521 SCL -> GPIO22
//   GY-521 AD0 -> GND (address 0x68) or 3V3 (address 0x69)

#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22

uint8_t mpuAddr = 0x68;

static const uint8_t REG_PWR_MGMT_1   = 0x6B;
static const uint8_t REG_WHO_AM_I     = 0x75;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_GYRO_CONFIG  = 0x1B;
static const uint8_t REG_CONFIG       = 0x1A;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mpuAddr, (int)len) != (int)len) return false;
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

void scanBus() {
  Serial.println("Scanning I2C bus...");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  device at 0x%02X\n", a);
      found++;
    }
  }
  if (!found) Serial.println("  nothing found - check wiring/power");
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  scanBus();

  // Pick whichever MPU address answers
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0) mpuAddr = 0x68;
  else {
    Wire.beginTransmission(0x69);
    if (Wire.endTransmission() == 0) mpuAddr = 0x69;
    else {
      Serial.println("No MPU-6050 at 0x68 or 0x69. Halting.");
      while (true) delay(1000);
    }
  }

  uint8_t who = 0;
  readRegs(REG_WHO_AM_I, &who, 1);
  Serial.printf("MPU at 0x%02X, WHO_AM_I = 0x%02X ", mpuAddr, who);
  Serial.println((who == 0x68 || who == 0x98 || who == 0x70 || who == 0x72)
                 ? "(ok)" : "(unexpected - clone or bad wiring)");

  writeReg(REG_PWR_MGMT_1, 0x01);    // wake up, gyro X PLL clock
  writeReg(REG_CONFIG, 0x03);        // digital low-pass ~44 Hz
  writeReg(REG_ACCEL_CONFIG, 0x00);  // +-2 g   -> 16384 LSB/g
  writeReg(REG_GYRO_CONFIG, 0x00);   // +-250 dps -> 131 LSB/(deg/s)
  delay(100);
  Serial.println("ax(g) ay(g) az(g) | gx gy gz (deg/s) | temp(C)");
}

void loop() {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) {
    Serial.println("I2C read failed");
    delay(500);
    return;
  }
  int16_t ax = (b[0] << 8) | b[1];
  int16_t ay = (b[2] << 8) | b[3];
  int16_t az = (b[4] << 8) | b[5];
  int16_t t  = (b[6] << 8) | b[7];
  int16_t gx = (b[8] << 8) | b[9];
  int16_t gy = (b[10] << 8) | b[11];
  int16_t gz = (b[12] << 8) | b[13];

  Serial.printf("%6.2f %6.2f %6.2f | %7.1f %7.1f %7.1f | %5.1f\n",
                ax / 16384.0f, ay / 16384.0f, az / 16384.0f,
                gx / 131.0f, gy / 131.0f, gz / 131.0f,
                t / 340.0f + 36.53f);
  delay(100);
}

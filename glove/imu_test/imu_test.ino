#include <Wire.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define MPU_ADDR 0x68

// Reads len bytes starting at reg. Returns 0 on success, otherwise a step code.
int readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  int e = Wire.endTransmission(true);   // full stop, not repeated start
  if (e != 0) return 100 + e;           // 101..105: error sending the register address
  int got = Wire.requestFrom((int)MPU_ADDR, (int)len, (int)true);
  if (got != (int)len) return 200 + got; // 200+n: asked for len bytes, got n
  for (size_t i = 0; i < len; i++) buf[i] = Wire.read();
  return 0;
}

int writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission();
}

void setup() {
  Serial.begin(9600);
  delay(1500);
  Serial.println();
  Serial.println("raw MPU test v2 starting (9600 baud)");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  uint8_t who = 0;
  int r = readRegs(0x75, &who, 1);
  Serial.printf("WHO_AM_I: code=%d value=0x%02X\n", r, who);

  Serial.printf("wake write code=%d\n", writeReg(0x6B, 0x01));
  delay(100);
}

void loop() {
  uint8_t b[14];
  int r = readRegs(0x3B, b, 14);
  if (r != 0) {
    Serial.printf("read failed, code=%d\n", r);
    delay(500);
    return;
  }
  int16_t ax = (b[0] << 8) | b[1];
  int16_t ay = (b[2] << 8) | b[3];
  int16_t az = (b[4] << 8) | b[5];
  int16_t gx = (b[8] << 8) | b[9];
  int16_t gy = (b[10] << 8) | b[11];
  int16_t gz = (b[12] << 8) | b[13];
  Serial.printf("Accel g: %6.2f %6.2f %6.2f | Gyro dps: %7.1f %7.1f %7.1f\n",
                ax / 16384.0f, ay / 16384.0f, az / 16384.0f,
                gx / 131.0f, gy / 131.0f, gz / 131.0f);
  delay(200);
}
/*
  MPU CHECK - STANDALONE SINGLE-FILE SKETCH
  =========================================
  Verifies that the MPU-6050 is wired to the glove ESP32 and returns live raw data.
  No radio, no packets, no libraries. Paste into a new sketch and upload to the GLOVE board.

  Wiring:  MPU VCC -> 3V3   MPU GND -> GND   MPU SDA -> A0 (GPIO 26)   MPU SCL -> A1 (GPIO 25)
           Leave XDA, XCL, AD0, INT unconnected.

  At boot (keep the MPU still, flat, chip side up) it runs checks and prints PASS / WARN / FAIL:
    1. I2C scan: lists every device on the bus
    2. MPU answers at 0x68 or 0x69
    3. WHO_AM_I: which chip it is
    4. Wake-up and settings were accepted (read back)
    5. 50 reads in a row succeed
    6. Readings change between samples (sensor is live, not frozen)
    7. Gravity reads about 1 g
    8. Gyro reads about 0 while still
  Then it streams raw readings 5 times a second.
  Type r + Enter in the Serial Monitor to run the checks again.

  Board: "SparkFun ESP32 Thing Plus C" (or "ESP32 Dev Module"). Serial Monitor: 115200 baud.
  Works with esp32 board package 2.x or 3.x.
*/

#include <Wire.h>
#include <math.h>
#include <string.h>

#define SDA_PIN 26  // A0 (the board's own SDA/SCL pins 21/22 didn't work on the glove board)
#define SCL_PIN 25  // A1
#define I2C_HZ 100000          // slower than the glove's 400 kHz: more forgiving on a breadboard
#define PRINT_PERIOD_MS 200
#define RETRY_MS 1000

#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1 0x6B
#define REG_WHO_AM_I 0x75

#define ACCEL_CONFIG_4G 0x08   // same setting as the glove firmware
#define ACCEL_LSB_PER_G 8192.0f
#define GYRO_LSB_PER_DPS 131.0f  // +-250 deg/s

struct Sample {
  int16_t ax, ay, az, temp, gx, gy, gz;
};

static uint8_t mpu_addr = 0;  // 0 = not found
static uint8_t who_am_i = 0;
static int n_pass = 0, n_fail = 0, n_warn = 0;
static uint32_t read_fail_count = 0;
static uint32_t last_print_ms = 0;
static uint32_t last_retry_ms = 0;

// ------------------------------------------------------------------ I2C helpers

static bool write_reg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(mpu_addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool read_regs(uint8_t reg, uint8_t *buf, size_t count) {
  Wire.beginTransmission(mpu_addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if ((size_t)Wire.requestFrom((uint16_t)mpu_addr, count, true) != count) return false;
  for (size_t i = 0; i < count; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

static bool read_sample(Sample *s) {
  uint8_t b[14];
  if (!read_regs(REG_ACCEL_XOUT_H, b, sizeof b)) return false;
  s->ax = (int16_t)((b[0] << 8) | b[1]);
  s->ay = (int16_t)((b[2] << 8) | b[3]);
  s->az = (int16_t)((b[4] << 8) | b[5]);
  s->temp = (int16_t)((b[6] << 8) | b[7]);
  s->gx = (int16_t)((b[8] << 8) | b[9]);
  s->gy = (int16_t)((b[10] << 8) | b[11]);
  s->gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

static bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool configure() {
  return write_reg(REG_PWR_MGMT_1, 0x01) &&           // wake up, clock from the X gyro
         write_reg(REG_CONFIG, 0x04) &&               // low-pass filter ~21 Hz
         write_reg(REG_GYRO_CONFIG, 0x00) &&          // +-250 deg/s
         write_reg(REG_ACCEL_CONFIG, ACCEL_CONFIG_4G);  // +-4 g
}

static const char *chip_name(uint8_t who) {
  switch (who) {
    case 0x68: return "MPU-6050";
    case 0x70: return "MPU-6500";
    case 0x71: return "MPU-9250";
    case 0x73: return "MPU-9255";
    default: return NULL;
  }
}

// ------------------------------------------------------------------ check reporting

static void pass(const char *msg) { n_pass++; Serial.printf("  PASS  %s\n", msg); }
static void fail(const char *msg) { n_fail++; Serial.printf("  FAIL  %s\n", msg); }
static void warn(const char *msg) { n_warn++; Serial.printf("  WARN  %s\n", msg); }

static void print_summary() {
  Serial.printf("MPU CHECK RESULT: %d passed, %d failed, %d warnings\n", n_pass, n_fail, n_warn);
  if (n_fail == 0) {
    Serial.println("=> The MPU is connected and returning live data. Streaming readings below.");
  } else {
    Serial.println("=> Fix the FAIL lines first. Type r + Enter to re-run.");
  }
  Serial.println();
}

// ------------------------------------------------------------------ boot checks

static void scan_bus() {
  Serial.printf("I2C scan (SDA=%d, SCL=%d):\n", SDA_PIN, SCL_PIN);
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (!probe(a)) continue;
    found++;
    const char *note = "";
    if (a == 0x68) note = "  <- MPU (AD0 low or unconnected)";
    else if (a == 0x69) note = "  <- MPU (AD0 high)";
    else if (a == 0x36) note = "  <- the board's own battery fuel gauge (ignore)";
    Serial.printf("        device at 0x%02X%s\n", a, note);
  }
  if (found == 0) Serial.println("        no devices at all: check SDA/SCL wires and 3V3/GND");
}

static void run_checks() {
  char msg[160];
  n_pass = n_fail = n_warn = 0;
  Serial.println();
  Serial.println("=== MPU CHECK (keep the MPU still, flat, chip side up) ===");

  scan_bus();

  // 1. Find it
  mpu_addr = 0;
  if (probe(0x68)) mpu_addr = 0x68;
  else if (probe(0x69)) mpu_addr = 0x69;
  if (mpu_addr == 0) {
    fail("no MPU at 0x68 or 0x69. Check: VCC->3V3, GND->GND, SDA->A0, SCL->A1,");
    Serial.println("        SDA/SCL not swapped, header soldered, each pin in its own breadboard row.");
    print_summary();
    return;
  }
  snprintf(msg, sizeof msg, "MPU answers at 0x%02X", mpu_addr);
  pass(msg);

  // 2. Which chip
  if (!read_regs(REG_WHO_AM_I, &who_am_i, 1)) {
    fail("could not read WHO_AM_I (it answered its address but not a read)");
    print_summary();
    return;
  }
  const char *name = chip_name(who_am_i);
  if (name) {
    snprintf(msg, sizeof msg, "WHO_AM_I = 0x%02X (%s)", who_am_i, name);
    pass(msg);
  } else {
    snprintf(msg, sizeof msg, "WHO_AM_I = 0x%02X: not a genuine MPU-6050 ID (common on clone boards).", who_am_i);
    warn(msg);
    Serial.println("        Data may still be fine: go by the checks below.");
  }

  // 3. Wake up and settings
  bool wrote = configure();
  delay(100);
  uint8_t pwr = 0xFF, acfg = 0xFF;
  bool readback = read_regs(REG_PWR_MGMT_1, &pwr, 1) && read_regs(REG_ACCEL_CONFIG, &acfg, 1);
  if (wrote && readback && (pwr & 0x40) == 0 && acfg == ACCEL_CONFIG_4G) {
    pass("woke up and accepted settings (+-4 g, ~21 Hz filter)");
  } else {
    snprintf(msg, sizeof msg, "settings not accepted (write=%d readback=%d PWR=0x%02X ACCEL=0x%02X)",
             wrote, readback, pwr, acfg);
    fail(msg);
  }

  // 4-8. Sample for one second
  const int N = 50;
  int good = 0;
  bool changed = false, all_dead = true;
  Sample first = {0}, s;
  float sum_ax = 0, sum_ay = 0, sum_az = 0, sum_gx = 0, sum_gy = 0, sum_gz = 0, sum_t = 0;
  for (int i = 0; i < N; i++) {
    if (read_sample(&s)) {
      if (good == 0) first = s;
      else if (memcmp(&s, &first, sizeof s) != 0) changed = true;
      if (!((s.ax == 0 && s.ay == 0 && s.az == 0) || (s.ax == -1 && s.ay == -1 && s.az == -1))) all_dead = false;
      good++;
      sum_ax += s.ax; sum_ay += s.ay; sum_az += s.az;
      sum_gx += s.gx; sum_gy += s.gy; sum_gz += s.gz;
      sum_t += s.temp;
    }
    delay(20);
  }

  snprintf(msg, sizeof msg, "%d/%d reads succeeded", good, N);
  if (good == N) pass(msg);
  else if (good == 0) { fail(msg); print_summary(); return; }
  else {
    warn(msg);
    Serial.println("        some reads failed: loose wire or unsoldered header?");
  }

  if (all_dead) fail("accelerometer reads all 0 or all -1: sensor is not producing data");
  else if (changed) pass("readings change between samples (sensor is live, not frozen)");
  else fail("every reading identical: sensor looks frozen");

  float ax = sum_ax / good / ACCEL_LSB_PER_G, ay = sum_ay / good / ACCEL_LSB_PER_G, az = sum_az / good / ACCEL_LSB_PER_G;
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  snprintf(msg, sizeof msg, "gravity = %.2f g (expect about 1.00)  [x=%+.2f y=%+.2f z=%+.2f]", mag, ax, ay, az);
  if (mag > 0.90f && mag < 1.10f) pass(msg);
  else if (mag > 0.70f && mag < 1.30f) warn(msg);
  else fail(msg);
  if (fabsf(az) < 0.8f) {
    Serial.println("        note: gravity is not on Z. Fine if the MPU isn't lying flat chip-up.");
  }

  float gx = sum_gx / good / GYRO_LSB_PER_DPS, gy = sum_gy / good / GYRO_LSB_PER_DPS, gz = sum_gz / good / GYRO_LSB_PER_DPS;
  float gmax = fmaxf(fabsf(gx), fmaxf(fabsf(gy), fabsf(gz)));
  snprintf(msg, sizeof msg, "gyro at rest = %+.1f, %+.1f, %+.1f deg/s (expect near 0)", gx, gy, gz);
  if (gmax < 10.0f) pass(msg);
  else {
    warn(msg);
    Serial.println("        large gyro offset (or it moved). The glove only uses the accelerometer.");
  }

  Serial.printf("        temperature about %.1f C (MPU-6050 formula)\n", sum_t / good / 340.0f + 36.53f);
  print_summary();
}

// ------------------------------------------------------------------ main

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("MPU CHECK starting");
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_HZ);
  run_checks();
  last_retry_ms = millis();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'r' || c == 'R') run_checks();
  }

  uint32_t now = millis();
  if (now - last_print_ms < PRINT_PERIOD_MS) return;
  last_print_ms = now;

  if (mpu_addr == 0) {
    if (now - last_retry_ms >= RETRY_MS) {
      last_retry_ms = now;
      if (probe(0x68)) mpu_addr = 0x68;
      else if (probe(0x69)) mpu_addr = 0x69;
      if (mpu_addr != 0 && configure()) {
        Serial.printf("MPU found at 0x%02X. Type r + Enter to run the full checks.\n", mpu_addr);
      } else {
        mpu_addr = 0;
        Serial.println("no MPU (retrying every second)");
      }
    }
    return;
  }

  Sample s;
  if (!read_sample(&s)) {
    read_fail_count++;
    Serial.printf("read FAILED (%lu so far): check wires. Searching again...\n", (unsigned long)read_fail_count);
    mpu_addr = 0;
    last_retry_ms = now;
    return;
  }

  float ax = s.ax / ACCEL_LSB_PER_G, ay = s.ay / ACCEL_LSB_PER_G, az = s.az / ACCEL_LSB_PER_G;
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  const float rad_to_deg = 180.0f / 3.14159265f;
  float pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * rad_to_deg;  // same math as the glove
  float roll = atan2f(ay, az) * rad_to_deg;

  Serial.printf("raw=%6d,%6d,%6d | g=%+.2f,%+.2f,%+.2f |a|=%.2f | gyro=%+6.1f,%+6.1f,%+6.1f dps | pitch=%6.1f roll=%6.1f | readfail=%lu\n",
                s.ax, s.ay, s.az, ax, ay, az, mag, s.gx / GYRO_LSB_PER_DPS, s.gy / GYRO_LSB_PER_DPS,
                s.gz / GYRO_LSB_PER_DPS, pitch, roll, (unsigned long)read_fail_count);
}

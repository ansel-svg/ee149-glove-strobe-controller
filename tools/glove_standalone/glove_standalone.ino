/*
  GLOVE (TRANSMITTER) - STANDALONE SINGLE-FILE VERSION
  ====================================================
  For a fresh Arduino IDE with none of the repo's files. Paste this whole file into a new
  sketch and upload it to the GLOVE ESP32. Works with esp32 board package 2.x or 3.x.

  This is a copy of glove/glove.ino + glove/src/* folded into one file, for bring-up.
  The repo version is the source of truth: if you change anything here (pins, axis signs),
  copy the change back into glove/src/glove_config.h.

  The packet it sends is byte-for-byte the one in glove_packet.h (27 bytes, team ID 0xEE14),
  so the real receiver (receiver/receiver.ino) accepts it unchanged.

  TESTING WITHOUT SENSORS
    SIMULATE_SENSORS 1 : no IMU or flex sensors needed. Sends made-up readings:
                         pitch sweeps -45..+45 over 4 s, roll -60..+60 over 6 s,
                         fingers open/closed every 4 s. Real ESP-NOW packets are sent.
    RUN_SELF_TEST 1    : at boot, checks the pitch/roll math, flex averaging and the
                         packet byte layout, and prints PASS/FAIL for each.
    Serial Monitor commands (type the letter, press Enter) while simulating:
      m  toggle motion: sweeping angles <-> hand held still at pitch 0, roll 0
      o  fingers forced open        c  fingers forced closed (fist)
      a  fingers auto (open/closed every 4 s)
      i  toggle a simulated IMU failure (packets carry the IMU-failed flag)
      s  pause / resume sending (to test the receiver's link-loss fade)
      h  print this help

  Board: "SparkFun ESP32 Thing Plus C" (or "ESP32 Dev Module"). Serial Monitor: 115200 baud.
*/

#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

// =====================================================================================
// TEST SETTINGS
// =====================================================================================

#define SIMULATE_SENSORS 1   // 1 = fake sensor readings (no IMU / flex needed); 0 = real sensors
#define RUN_SELF_TEST 1      // 1 = run the built-in checks at boot

// =====================================================================================
// SETTINGS - edit these
// =====================================================================================

// Flex sensor pins (GPIO numbers), thumb..pinky. -1 = not wired (sends 0).
// Must be ADC1 pins (GPIO 32-39). Thing Plus labels: A2 = 34, A3 = 39, A4 = 36, A5 = 35.
#define FLEX_PIN_THUMB -1
#define FLEX_PIN_INDEX 34   // A2
#define FLEX_PIN_MIDDLE 39  // A3
#define FLEX_PIN_RING 36    // A4
#define FLEX_PIN_PINKY 35   // A5

// MPU-6050 I2C pins. Address 0x68 or 0x69 is found automatically.
// On A0/A1, not the board's SDA/SCL pins (21/22): the MPU never answered on 21/22 on the
// glove board. I2C is digital, so A0/A1 being unusable for analog with the radio on is fine.
#define IMU_SDA_PIN 26  // A0
#define IMU_SCL_PIN 25  // A1

// IMU mounting fix-ups. Set after the first run with real sensors:
//   hand flat should read pitch ~0, roll ~0 (not ~180)    -> else IMU_Z_SIGN -1
//   fingers tilted up should make pitch go positive       -> else IMU_X_SIGN -1
//   tilting fingers moves roll instead of pitch            -> IMU_SWAP_XY 1
//   roll goes the opposite way to what you want            -> IMU_Y_SIGN -1
#define IMU_SWAP_XY 0
#define IMU_X_SIGN 1
#define IMU_Y_SIGN 1
#define IMU_Z_SIGN 1

#define GLOVE_SEND_PERIOD_MS 20     // 50 packets per second
#define FLEX_SAMPLES 4              // ADC reads averaged per finger
#define GLOVE_DEBUG_PRINT 1         // 1 = print readings to the Serial Monitor
#define GLOVE_DEBUG_PERIOD_MS 200
#define GLOVE_LED_PIN 13            // blue STAT LED: blinks = sending, solid = IMU missing

// Simulated flex readings. Match the receiver's test-mode calibration values.
#define SIM_FLEX_OPEN 1000
#define SIM_FLEX_CLOSED 3000

// =====================================================================================
// PACKET - must match receiver/src/glove_packet.h exactly. Do not change.
// =====================================================================================

#define GLOVE_MAGIC 0xEE14
#define GLOVE_VERSION 1
#define GLOVE_FINGER_COUNT 5
#define GLOVE_FLAG_IMU_FAILED 0x01
#define ESPNOW_CHANNEL 1
static const uint8_t receiver_mac[6] = {0x02, 0x47, 0x4C, 0x56, 0x00, 0x01};

typedef struct __attribute__((packed)) {
  uint16_t magic;
  uint8_t version;
  uint8_t finger_count;
  uint32_t seq;
  float pitch_deg;
  float roll_deg;
  uint16_t flex_raw[GLOVE_FINGER_COUNT];
  uint8_t flags;  // bit 0: IMU read failed
} GlovePacket;

static_assert(sizeof(GlovePacket) == 27, "GlovePacket must be 27 bytes to match the receiver");

static void build_packet(GlovePacket *p, uint32_t seq, float pitch_deg, float roll_deg,
                         const uint16_t flex_raw[GLOVE_FINGER_COUNT], bool imu_ok) {
  memset(p, 0, sizeof *p);
  p->magic = GLOVE_MAGIC;
  p->version = GLOVE_VERSION;
  p->finger_count = GLOVE_FINGER_COUNT;
  p->seq = seq;
  p->pitch_deg = imu_ok ? pitch_deg : 0.0f;
  p->roll_deg = imu_ok ? roll_deg : 0.0f;
  if (!imu_ok) p->flags |= GLOVE_FLAG_IMU_FAILED;
  for (int i = 0; i < GLOVE_FINGER_COUNT; i++) p->flex_raw[i] = flex_raw[i];
}

// =====================================================================================
// IMU (MPU-6050, raw I2C - no library needed)
// =====================================================================================

#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_CONFIG 0x1A
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define IMU_RETRY_MS 1000

static uint8_t imu_addr = 0;  // 0 = not found yet
static uint32_t last_imu_try_ms = 0;

static bool imu_write(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imu_addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool imu_begin() {
  imu_addr = 0;
  const uint8_t candidates[2] = {0x68, 0x69};  // AD0 low/unconnected, AD0 high
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      imu_addr = candidates[i];
      break;
    }
  }
  if (imu_addr == 0) return false;

  bool ok = imu_write(MPU_REG_PWR_MGMT_1, 0x01);       // wake up, clock from the X gyro
  ok = ok && imu_write(MPU_REG_CONFIG, 0x04);          // low-pass filter ~21 Hz
  ok = ok && imu_write(MPU_REG_ACCEL_CONFIG, 0x08);    // +-4 g
  if (!ok) imu_addr = 0;
  return ok;
}

static int16_t read_i16() {
  int hi = Wire.read();  // two statements: the bytes must be read in this order
  int lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

static bool imu_read(float *ax, float *ay, float *az) {
  if (imu_addr == 0) return false;
  Wire.beginTransmission(imu_addr);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)imu_addr, (size_t)6, true) != 6) return false;
  *ax = (float)read_i16();
  *ay = (float)read_i16();
  *az = (float)read_i16();
  return true;
}

static void to_hand_frame(float sx, float sy, float sz, float *ax, float *ay, float *az) {
#if IMU_SWAP_XY
  float t = sx;
  sx = sy;
  sy = t;
#endif
  *ax = IMU_X_SIGN * sx;
  *ay = IMU_Y_SIGN * sy;
  *az = IMU_Z_SIGN * sz;
}

// Accelerometer -> pitch/roll in degrees. Flat hand = 0, 0. Any units work.
static void imu_angles(float ax, float ay, float az, float *pitch_deg, float *roll_deg) {
  const float rad_to_deg = 180.0f / 3.14159265f;
  *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * rad_to_deg;
  *roll_deg = atan2f(ay, az) * rad_to_deg;
}

// =====================================================================================
// FLEX SENSORS
// =====================================================================================

#define FLEX_ADC_MAX 4095

static const int flex_pins[GLOVE_FINGER_COUNT] = {
  FLEX_PIN_THUMB, FLEX_PIN_INDEX, FLEX_PIN_MIDDLE, FLEX_PIN_RING, FLEX_PIN_PINKY,
};

static uint16_t flex_average(const uint16_t *samples, int count) {
  if (samples == NULL || count <= 0) return 0;
  uint32_t sum = 0;
  for (int i = 0; i < count; i++) sum += samples[i] > FLEX_ADC_MAX ? FLEX_ADC_MAX : samples[i];
  return (uint16_t)((sum + count / 2) / count);
}

static void flex_read_all(uint16_t out[GLOVE_FINGER_COUNT]) {
  for (int i = 0; i < GLOVE_FINGER_COUNT; i++) {
    if (flex_pins[i] < 0) {
      out[i] = 0;
      continue;
    }
    uint16_t samples[FLEX_SAMPLES];
    for (int j = 0; j < FLEX_SAMPLES; j++) samples[j] = (uint16_t)analogRead(flex_pins[i]);
    out[i] = flex_average(samples, FLEX_SAMPLES);
  }
}

// =====================================================================================
// SIMULATED SENSORS (SIMULATE_SENSORS 1)
// =====================================================================================

static char sim_fingers = 'a';     // 'a' auto, 'o' open, 'c' closed
static bool sim_moving = true;     // false = hand held still at 0, 0
static bool sim_imu_fail = false;
static bool sending_paused = false;

static void sim_read(uint32_t now, float *pitch, float *roll, uint16_t flex[GLOVE_FINGER_COUNT]) {
  if (sim_moving) {
    uint32_t pp = now % 4000;
    if (pp >= 2000) pp = 4000 - pp;
    *pitch = -45.0f + 90.0f * (pp / 2000.0f);
    uint32_t rp = now % 6000;
    if (rp >= 3000) rp = 6000 - rp;
    *roll = -60.0f + 120.0f * (rp / 3000.0f);
  } else {
    *pitch = 0.0f;
    *roll = 0.0f;
  }
  bool closed = sim_fingers == 'c' || (sim_fingers == 'a' && (now / 4000) % 2 == 1);
  for (int i = 0; i < GLOVE_FINGER_COUNT; i++) {
    flex[i] = flex_pins[i] < 0 ? 0 : (closed ? SIM_FLEX_CLOSED : SIM_FLEX_OPEN);
  }
}

static void print_help() {
  Serial.println("Commands: m=motion on/off  o=open  c=fist  a=auto fingers  i=IMU fail on/off  s=pause/resume  h=help");
}

static void handle_command(char ch) {
  switch (ch) {
    case 'm': sim_moving = !sim_moving; Serial.printf("CMD motion %s\n", sim_moving ? "SWEEPING" : "STILL at 0,0"); break;
    case 'o': sim_fingers = 'o'; Serial.println("CMD fingers OPEN"); break;
    case 'c': sim_fingers = 'c'; Serial.println("CMD fingers CLOSED (fist)"); break;
    case 'a': sim_fingers = 'a'; Serial.println("CMD fingers AUTO (toggle every 4 s)"); break;
    case 'i': sim_imu_fail = !sim_imu_fail; Serial.printf("CMD simulated IMU failure %s\n", sim_imu_fail ? "ON" : "OFF"); break;
    case 's': sending_paused = !sending_paused; Serial.printf("CMD sending %s\n", sending_paused ? "PAUSED" : "RESUMED"); break;
    case 'h': print_help(); break;
    default: break;  // ignore newlines and anything else
  }
}

// =====================================================================================
// SELF-TEST (RUN_SELF_TEST 1) - same checks as glove/test on the laptop
// =====================================================================================

static int st_pass = 0, st_fail = 0;

static void st_check(bool ok, const char *what) {
  if (ok) st_pass++; else st_fail++;
  Serial.printf("  %s  %s\n", ok ? "PASS" : "FAIL", what);
}

static bool near_deg(float a, float b) { return fabsf(a - b) < 0.5f; }

static void run_self_test() {
  Serial.println("SELF-TEST: pitch/roll math");
  const float g = 9.81f, s45 = 0.70710678f;
  float p, r;
  imu_angles(0, 0, g, &p, &r);              st_check(near_deg(p, 0) && near_deg(r, 0), "flat hand: pitch 0, roll 0");
  imu_angles(-g * s45, 0, g * s45, &p, &r); st_check(near_deg(p, 45) && near_deg(r, 0), "fingers up 45: pitch +45");
  imu_angles(g * s45, 0, g * s45, &p, &r);  st_check(near_deg(p, -45), "fingers down 45: pitch -45");
  imu_angles(0, g * s45, g * s45, &p, &r);  st_check(near_deg(p, 0) && near_deg(r, 45), "rolled 45: roll +45");
  imu_angles(0, -g * 0.5f, g * 0.866f, &p, &r); st_check(near_deg(r, -30), "rolled other way 30: roll -30");
  imu_angles(-g, 0, 0, &p, &r);             st_check(near_deg(p, 90), "pointing straight up: pitch 90");
  imu_angles(0, 0, 0, &p, &r);              st_check(!isnan(p) && !isnan(r), "all zeros: no NaN");

  Serial.println("SELF-TEST: flex averaging");
  const uint16_t reads[4] = {1000, 1002, 1001, 1003};
  st_check(flex_average(reads, 4) == 1002, "averages 4 reads (rounded) = 1002");
  const uint16_t big[2] = {5000, 4095};
  st_check(flex_average(big, 2) == 4095, "clamps to 4095");
  st_check(flex_average(reads, 0) == 0, "no reads gives 0");

  Serial.println("SELF-TEST: packet layout (what the receiver expects)");
  const uint16_t flex[GLOVE_FINGER_COUNT] = {1000, 1500, 2000, 2500, 3000};
  GlovePacket pkt;
  memset(&pkt, 0xAB, sizeof pkt);
  build_packet(&pkt, 7, 12.5f, -30.0f, flex, true);
  const uint8_t *b = (const uint8_t *)&pkt;
  st_check(sizeof(GlovePacket) == 27, "packet is 27 bytes");
  st_check(b[0] == 0x14 && b[1] == 0xEE, "team ID 0xEE14, little endian, at bytes 0-1");
  st_check(b[2] == 1 && b[3] == 5, "version 1, 5 fingers");
  st_check(b[4] == 7 && b[5] == 0 && b[6] == 0 && b[7] == 0, "seq at bytes 4-7");
  st_check(pkt.pitch_deg == 12.5f && pkt.roll_deg == -30.0f, "pitch and roll copied");
  st_check(pkt.flex_raw[0] == 1000 && pkt.flex_raw[4] == 3000, "flex copied in finger order");
  st_check(b[26] == 0, "flags last byte, 0 when IMU ok");
  build_packet(&pkt, 8, 99.0f, 99.0f, flex, false);
  st_check((pkt.flags & GLOVE_FLAG_IMU_FAILED) && pkt.pitch_deg == 0.0f && pkt.roll_deg == 0.0f,
           "IMU failed: flag set, angles zeroed");
  st_check(pkt.flex_raw[2] == 2000, "IMU failed: flex still sent");

  Serial.printf("SELF-TEST RESULT: %d passed, %d failed%s\n", st_pass, st_fail,
                st_fail ? "   <-- SOMETHING IS WRONG, do not trust the output" : "");
}

// =====================================================================================
// ESP-NOW
// =====================================================================================

static bool radio_ok = false;

static bool radio_begin() {
  WiFi.mode(WIFI_STA);
  esp_err_t err = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (err != ESP_OK) Serial.printf("LOG RADIO channel err=%d\n", (int)err);

  err = esp_now_init();
  if (err != ESP_OK) {
    Serial.printf("LOG RADIO esp_now_init err=%d\n", (int)err);
    return false;
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, receiver_mac, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  err = esp_now_add_peer(&peer);
  if (err != ESP_OK) {
    Serial.printf("LOG RADIO add peer err=%d\n", (int)err);
    return false;
  }
  return true;
}

// =====================================================================================
// MAIN
// =====================================================================================

static uint32_t seq = 0;
static uint32_t last_send_ms = 0;
static uint32_t send_fail_count = 0;
static uint32_t last_debug_ms = 0;
static uint32_t last_led_ms = 0;
static bool led_on = false;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("LOG GLOVE starting (standalone)");

  pinMode(GLOVE_LED_PIN, OUTPUT);

#if RUN_SELF_TEST
  run_self_test();
#endif

#if SIMULATE_SENSORS
  Serial.println("LOG SENSORS SIMULATED (SIMULATE_SENSORS 1): no IMU or flex sensors are read");
  print_help();
#else
  analogReadResolution(12);  // 0-4095
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire.setClock(400000);
  if (imu_begin()) {
    Serial.printf("LOG IMU found at 0x%02X\n", imu_addr);
  } else {
    Serial.println("LOG IMU not found: check SDA/SCL/3V3/GND. Retrying every second.");
  }
  last_imu_try_ms = millis();
#endif

  radio_ok = radio_begin();
  Serial.printf("LOG RADIO %s, sending to %02X:%02X:%02X:%02X:%02X:%02X on channel %d\n",
                radio_ok ? "ok" : "FAILED", receiver_mac[0], receiver_mac[1], receiver_mac[2],
                receiver_mac[3], receiver_mac[4], receiver_mac[5], ESPNOW_CHANNEL);
}

void loop() {
#if SIMULATE_SENSORS
  while (Serial.available() > 0) handle_command((char)Serial.read());
#endif

  uint32_t now = millis();
  if (now - last_send_ms < GLOVE_SEND_PERIOD_MS) return;
  last_send_ms = now;

  float sx = 0, sy = 0, sz = 0, pitch = 0, roll = 0;
  uint16_t flex[GLOVE_FINGER_COUNT];
  bool imu_ok;

#if SIMULATE_SENSORS
  imu_ok = !sim_imu_fail;
  sim_read(now, &pitch, &roll, flex);
#else
  // IMU: if it stopped answering, look for it again once a second.
  if (imu_addr == 0 && now - last_imu_try_ms >= IMU_RETRY_MS) {
    last_imu_try_ms = now;
    if (imu_begin()) Serial.printf("LOG IMU found at 0x%02X\n", imu_addr);
  }
  imu_ok = imu_read(&sx, &sy, &sz);
  if (!imu_ok && imu_addr != 0) {
    Serial.println("LOG IMU read failed");
    imu_addr = 0;
    last_imu_try_ms = now;
  }
  float ax, ay, az;
  to_hand_frame(sx, sy, sz, &ax, &ay, &az);
  if (imu_ok) imu_angles(ax, ay, az, &pitch, &roll);
  flex_read_all(flex);
#endif

  // A failed IMU still sends, with the flag set: the receiver drops it and fades to black.
  GlovePacket packet;
  build_packet(&packet, seq++, pitch, roll, flex, imu_ok);
  if (radio_ok && !sending_paused &&
      esp_now_send(receiver_mac, (const uint8_t *)&packet, sizeof packet) != ESP_OK) {
    send_fail_count++;
  }

  if (!imu_ok) {
    digitalWrite(GLOVE_LED_PIN, HIGH);
  } else if (sending_paused) {
    digitalWrite(GLOVE_LED_PIN, LOW);
  } else if (now - last_led_ms >= 250) {
    last_led_ms = now;
    led_on = !led_on;
    digitalWrite(GLOVE_LED_PIN, led_on ? HIGH : LOW);
  }

#if GLOVE_DEBUG_PRINT
  if (now - last_debug_ms >= GLOVE_DEBUG_PERIOD_MS) {
    last_debug_ms = now;
    Serial.printf("seq=%lu imu=%s pitch=%6.1f roll=%6.1f raw=%6.0f,%6.0f,%6.0f flex=%u,%u,%u,%u,%u sendfail=%lu%s\n",
                  (unsigned long)packet.seq, imu_ok ? "ok" : "FAIL", pitch, roll, sx, sy, sz,
                  flex[0], flex[1], flex[2], flex[3], flex[4], (unsigned long)send_fail_count,
                  sending_paused ? " (PAUSED)" : "");
  }
#endif
}

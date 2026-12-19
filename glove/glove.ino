/*
	Sketch entry point for the glove (transmitter).
	Every GLOVE_SEND_PERIOD_MS: reads the MPU-6050 (accelerometer + gyro) over I2C and the flex
	sensors on the ADC, fuses accel and gyro into pitch and roll (src/imu.c), turns them into one
	GlovePacket, and sends it over ESP-NOW to the receiver.
	All calibration, flex smoothing and light mapping happen on the receiver.

	Input: MPU-6050 accelerometer and gyro (I2C), flex sensors (ADC1 pins)

	Output: GlovePacket over ESP-NOW to RECEIVER_MAC on ESPNOW_CHANNEL;
	debug lines on Serial (115200 baud) when GLOVE_DEBUG_PRINT is 1

	Interfaces with: src/glove_config.h, src/imu.h, src/flex.h, src/radio.h, src/glove_packet.h
*/

#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>
#include "src/glove_config.h"
#include "src/glove_packet.h"
#include "src/imu.h"
#include "src/flex.h"
#include "src/radio.h"

// ---------- MPU-6050 ----------

#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_CONFIG 0x1A
#define MPU_REG_GYRO_CONFIG 0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define IMU_RETRY_MS 1000

// Gyro range +-1000 deg/s (GYRO_CONFIG FS_SEL 2): fast wrist flicks stay in range.
#define MPU_GYRO_FS_1000 0x10
#define GYRO_LSB_PER_DPS 32.8f

static uint8_t imu_addr = 0;  // 0 = not found yet
static uint32_t last_imu_try_ms = 0;

static bool imu_write(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imu_addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Finds the MPU-6050 at 0x68 (AD0 low or unconnected) or 0x69 (AD0 high), wakes it and sets it up.
static bool imu_begin(void) {
  imu_addr = 0;
  const uint8_t candidates[2] = {0x68, 0x69};
  for (int i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) {
      imu_addr = candidates[i];
      break;
    }
  }
  if (imu_addr == 0) return false;

  bool ok = imu_write(MPU_REG_PWR_MGMT_1, 0x01);  // wake up, clock from the X gyro
  ok = ok && imu_write(MPU_REG_CONFIG, IMU_DLPF_CFG);  // low-pass filter, see glove_config.h
  ok = ok && imu_write(MPU_REG_GYRO_CONFIG, MPU_GYRO_FS_1000);
  ok = ok && imu_write(MPU_REG_ACCEL_CONFIG, 0x08);  // +-4 g
  if (!ok) imu_addr = 0;
  return ok;
}

static int16_t read_i16(void) {
  int hi = Wire.read();  // two statements: the bytes must be read in this order
  int lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// One burst of 14 registers: accel x, y, z, temperature, gyro x, y, z. Accel stays in raw counts
// (only its direction is used); gyro is converted to deg/s.
static bool imu_read(ImuSample *sample) {
  if (imu_addr == 0) return false;
  Wire.beginTransmission(imu_addr);
  Wire.write(MPU_REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)imu_addr, (size_t)14, true) != 14) return false;
  for (int i = 0; i < 3; i++) sample->accel[i] = (float)read_i16();
  (void)read_i16();  // temperature, unused
  for (int i = 0; i < 3; i++) sample->gyro_dps[i] = (float)read_i16() / GYRO_LSB_PER_DPS;
  return true;
}

// Mounting fix-ups from glove_config.h. The pose module applies them to accel and gyro alike.
static const ImuMount imu_mount = {IMU_SWAP_XY != 0, IMU_X_SIGN, IMU_Y_SIGN, IMU_Z_SIGN};
static ImuPose imu_pose;
static uint32_t last_imu_us = 0;

// ---------- flex sensors ----------

static const int flex_pins[GLOVE_FINGER_COUNT] = {
  FLEX_PIN_THUMB, FLEX_PIN_INDEX, FLEX_PIN_MIDDLE, FLEX_PIN_RING, FLEX_PIN_PINKY,
};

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

// ---------- ESP-NOW ----------

static const uint8_t receiver_mac[6] = RECEIVER_MAC;
static bool radio_ok = false;

static bool radio_begin(void) {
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

// ---------- main loop ----------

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
  Serial.println("LOG GLOVE starting");

  pinMode(GLOVE_LED_PIN, OUTPUT);
  analogReadResolution(12);  // 0-4095, what FLEX_ADC_MAX and the receiver expect

  imu_pose_init(&imu_pose, imu_mount);
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  Wire.setClock(IMU_I2C_HZ);
  if (imu_begin()) {
    Serial.printf("LOG IMU found at 0x%02X\n", imu_addr);
  } else {
    Serial.println("LOG IMU not found: check SDA/SCL/3V3/GND. Retrying every second.");
  }
  last_imu_try_ms = millis();

  radio_ok = radio_begin();
  Serial.printf("LOG RADIO %s, sending to %02X:%02X:%02X:%02X:%02X:%02X on channel %d\n",
                radio_ok ? "ok" : "FAILED", receiver_mac[0], receiver_mac[1], receiver_mac[2],
                receiver_mac[3], receiver_mac[4], receiver_mac[5], ESPNOW_CHANNEL);
}

void loop() {
  uint32_t now = millis();
  if (now - last_send_ms < GLOVE_SEND_PERIOD_MS) return;
  last_send_ms = now;

  // IMU: if it stopped answering, try to find it again once a second.
  if (imu_addr == 0 && now - last_imu_try_ms >= IMU_RETRY_MS) {
    last_imu_try_ms = now;
    if (imu_begin()) Serial.printf("LOG IMU found at 0x%02X\n", imu_addr);
  }
  ImuSample sample = {};
  bool imu_ok = imu_read(&sample);
  if (!imu_ok && imu_addr != 0) {
    Serial.println("LOG IMU read failed");
    imu_addr = 0;  // re-detect on the next retry
    last_imu_try_ms = now;
  }

  // After an outage the gap is longer than IMU_MAX_GAP_S, so the pose restarts from the
  // accelerometer; the gyro offset measured at power-on is kept.
  float pitch = 0, roll = 0;
  if (imu_ok) {
    uint32_t now_us = micros();
    bool was_ready = imu_pose.gyro_ready;
    imu_pose_update(&imu_pose, &sample, (float)(now_us - last_imu_us) * 1e-6f);
    last_imu_us = now_us;
    if (imu_pose.gyro_ready && !was_ready) {
      Serial.printf("LOG IMU gyro ready, offset %.2f,%.2f,%.2f deg/s\n", imu_pose.gyro_bias_dps[0],
                    imu_pose.gyro_bias_dps[1], imu_pose.gyro_bias_dps[2]);
    }
    pitch = imu_pose.pitch_deg;
    roll = imu_pose.roll_deg;
  }

  uint16_t flex[GLOVE_FINGER_COUNT];
  flex_read_all(flex);

  // A failed IMU still sends a packet with the flag set: the receiver drops it and fades out.
  GlovePacket packet;
  radio_build_packet(&packet, seq++, pitch, roll, flex, imu_ok);
  if (radio_ok && esp_now_send(receiver_mac, (const uint8_t *)&packet, sizeof packet) != ESP_OK) {
    send_fail_count++;
  }

  // LED: blinks twice a second while sending, solid on while the IMU is missing.
  if (!imu_ok) {
    digitalWrite(GLOVE_LED_PIN, HIGH);
  } else if (now - last_led_ms >= 250) {
    last_led_ms = now;
    led_on = !led_on;
    digitalWrite(GLOVE_LED_PIN, led_on ? HIGH : LOW);
  }

#if GLOVE_DEBUG_PRINT
  if (now - last_debug_ms >= GLOVE_DEBUG_PERIOD_MS) {
    last_debug_ms = now;
    // gyro=cal: still measuring the gyro offset (hold the hand still), angles are accel only.
    Serial.printf("seq=%lu imu=%s gyro=%s pitch=%6.1f roll=%6.1f raw=%6.0f,%6.0f,%6.0f flex=%u,%u,%u,%u,%u sendfail=%lu\n",
                  (unsigned long)packet.seq, imu_ok ? "ok" : "FAIL", imu_pose.gyro_ready ? "ok" : "cal",
                  pitch, roll, sample.accel[0], sample.accel[1], sample.accel[2],
                  flex[0], flex[1], flex[2], flex[3], flex[4], (unsigned long)send_fail_count);
  }
#endif
}

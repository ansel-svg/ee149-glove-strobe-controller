/*
  RECEIVER CHECK - STANDALONE SINGLE-FILE LINK TESTER
  ===================================================
  For a fresh Arduino IDE with none of the repo's files. Upload to the RECEIVER ESP32
  (the one that will sit on the laptop) and open the Serial Monitor at 115200 baud.

  What it verifies, without sensors, DMX or the laptop pipe:
    1. The board can take the fixed receiver MAC 02:47:4C:56:00:01 that the glove sends to
       (the real receiver does the same thing at boot; this was never checked on hardware).
    2. ESP-NOW packets from the glove arrive, pass the same checks as the real receiver
       (27 bytes, team ID 0xEE14, version 1), and decode to sensible values.
    3. Link quality: packets per second (expect ~50), lost packets (seq gaps), rejects.
    4. Link-loss detection: "LINK LOST" after 500 ms without a packet (same timeout as the
       real receiver, which then fades the light to black).

  It does NOT drive the light. Once this passes, flash the real receiver/receiver.ino.
  Works with esp32 board package 2.x or 3.x.
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#include <string.h>

// ---------- packet: must match receiver/src/glove_packet.h exactly ----------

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
  uint8_t flags;
} GlovePacket;

static_assert(sizeof(GlovePacket) == 27, "GlovePacket must be 27 bytes");

// ---------- settings ----------

#define PRINT_PERIOD_MS 500
#define LINK_TIMEOUT_MS 500     // same as the real receiver
#define FIST_GUESS_LEVEL 2000   // raw flex average above this is shown as "closed?" (rough guide only)

// ---------- shared between the Wi-Fi task (callback) and loop() ----------

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static GlovePacket latest;
static bool have_packet = false;
static uint32_t rx_count = 0, reject_count = 0, gap_count = 0, imu_fail_count = 0;
static uint32_t last_seq = 0;
static bool have_seq = false;
static uint32_t last_rx_ms = 0;
static uint8_t last_sender[6] = {0};
static int last_reject_len = -1;

static void handle_packet(const uint8_t *mac, const uint8_t *data, int len) {
  if (data == NULL || len != (int)sizeof(GlovePacket)) {
    portENTER_CRITICAL(&mux);
    reject_count++;
    last_reject_len = len;
    portEXIT_CRITICAL(&mux);
    return;
  }
  GlovePacket p;
  memcpy(&p, data, sizeof p);
  if (p.magic != GLOVE_MAGIC || p.version != GLOVE_VERSION) {
    portENTER_CRITICAL(&mux);
    reject_count++;
    last_reject_len = len;
    portEXIT_CRITICAL(&mux);
    return;
  }
  uint32_t now = millis();
  portENTER_CRITICAL(&mux);
  rx_count++;
  if (have_seq && p.seq > last_seq) gap_count += p.seq - last_seq - 1;  // backward = glove restart
  last_seq = p.seq;
  have_seq = true;
  if (p.flags & GLOVE_FLAG_IMU_FAILED) imu_fail_count++;
  latest = p;
  have_packet = true;
  last_rx_ms = now;
  if (mac != NULL) memcpy(last_sender, mac, 6);
  portEXIT_CRITICAL(&mux);
}

// The receive callback's signature changed in esp32 board package 3.x.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handle_packet(info ? info->src_addr : NULL, data, len);
}
#else
static void on_recv(const uint8_t *mac, const uint8_t *data, int len) {
  handle_packet(mac, data, len);
}
#endif

static bool mac_equal(const uint8_t *a, const uint8_t *b) { return memcmp(a, b, 6) == 0; }

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("RECEIVER CHECK starting");
  Serial.printf("esp32 board package %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
                ESP_ARDUINO_VERSION_PATCH);

  WiFi.mode(WIFI_STA);

  // Same steps, same order, as receiver/espnow_link.c.
  esp_err_t err = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.printf("  %s  set channel %d (err=%d)\n", err == ESP_OK ? "PASS" : "FAIL", ESPNOW_CHANNEL, (int)err);

  err = esp_wifi_set_mac(WIFI_IF_STA, receiver_mac);
  Serial.printf("  %s  set MAC (err=%d)\n", err == ESP_OK ? "PASS" : "FAIL", (int)err);

  uint8_t mac[6] = {0};
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  bool mac_ok = mac_equal(mac, receiver_mac);
  Serial.printf("  %s  board MAC is %02X:%02X:%02X:%02X:%02X:%02X (glove sends to 02:47:4C:56:00:01)\n",
                mac_ok ? "PASS" : "FAIL", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  if (!mac_ok) {
    Serial.println("        -> the glove cannot reach this board. Tell the software team this MAC.");
  }

  err = esp_now_init();
  Serial.printf("  %s  esp_now_init (err=%d)\n", err == ESP_OK ? "PASS" : "FAIL", (int)err);
  err = esp_now_register_recv_cb(on_recv);
  Serial.printf("  %s  register receive callback (err=%d)\n", err == ESP_OK ? "PASS" : "FAIL", (int)err);

  Serial.println("Waiting for glove packets...");
}

void loop() {
  static uint32_t last_print_ms = 0;
  static uint32_t last_rx_snapshot = 0;
  static bool link_up = false;

  uint32_t now = millis();
  if (now - last_print_ms < PRINT_PERIOD_MS) return;
  uint32_t elapsed = now - last_print_ms;
  last_print_ms = now;

  GlovePacket p;
  bool have;
  uint32_t rx, rej, gaps, imu_fails, rx_ms;
  int rej_len;
  uint8_t sender[6];
  portENTER_CRITICAL(&mux);
  p = latest;
  have = have_packet;
  rx = rx_count;
  rej = reject_count;
  gaps = gap_count;
  imu_fails = imu_fail_count;
  rx_ms = last_rx_ms;
  rej_len = last_reject_len;
  memcpy(sender, last_sender, 6);
  portEXIT_CRITICAL(&mux);

  float rate = (rx - last_rx_snapshot) * 1000.0f / (float)elapsed;
  last_rx_snapshot = rx;

  if (!have) {
    Serial.printf("no glove packets yet  (rejected=%lu", (unsigned long)rej);
    if (rej > 0) Serial.printf(", last rejected length=%d: wrong sketch or old packet format?", rej_len);
    Serial.println(")");
    return;
  }

  bool fresh = (now - rx_ms) <= LINK_TIMEOUT_MS;
  if (fresh && !link_up) Serial.println("=== LINK OK ===");
  if (!fresh && link_up) Serial.println("=== LINK LOST (real receiver would now fade the light to black) ===");
  link_up = fresh;
  if (!fresh) {
    Serial.printf("no packet for %lu ms\n", (unsigned long)(now - rx_ms));
    return;
  }

  // Rough open/closed guess from the wired fingers (non-zero readings), for eyeballing only.
  uint32_t sum = 0;
  int n = 0;
  for (int i = 0; i < GLOVE_FINGER_COUNT; i++) {
    if (p.flex_raw[i] > 0) {
      sum += p.flex_raw[i];
      n++;
    }
  }
  const char *hand = n == 0 ? "?" : (sum / n > FIST_GUESS_LEVEL ? "closed?" : "open?");

  float loss = (rx + gaps) ? 100.0f * gaps / (float)(rx + gaps) : 0.0f;
  Serial.printf("seq=%lu pitch=%6.1f roll=%6.1f flex=%u,%u,%u,%u,%u hand=%s imu=%s | %.0f pkt/s rx=%lu lost=%lu (%.1f%%) rejected=%lu imufail=%lu | from %02X:%02X:%02X:%02X:%02X:%02X\n",
                (unsigned long)p.seq, p.pitch_deg, p.roll_deg, p.flex_raw[0], p.flex_raw[1], p.flex_raw[2],
                p.flex_raw[3], p.flex_raw[4], hand, (p.flags & GLOVE_FLAG_IMU_FAILED) ? "FAILED" : "ok", rate,
                (unsigned long)rx, (unsigned long)gaps, loss, (unsigned long)rej, (unsigned long)imu_fails,
                sender[0], sender[1], sender[2], sender[3], sender[4], sender[5]);
}

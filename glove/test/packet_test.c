// checks the packet the glove builds, and the flex averaging
#include <string.h>
#include "tu.h"
#include "radio.h"
#include "flex.h"

int main(void) {
  const uint16_t flex[GLOVE_FINGER_COUNT] = {1000, 1500, 2000, 2500, 3000};
  GlovePacket pkt;

  CHECK(sizeof(GlovePacket) == 27, "packet is 27 bytes");

  memset(&pkt, 0xAB, sizeof pkt);  // junk, to make sure everything gets overwritten
  radio_build_packet(&pkt, 7, 12.5f, -30.0f, flex, true);
  CHECK(pkt.magic == 0xEE14, "magic is 0xEE14");
  CHECK(pkt.version == 1, "version 1");
  CHECK(pkt.finger_count == 5, "5 fingers");
  CHECK(pkt.seq == 7, "seq is what we passed in");
  CHECK(pkt.pitch_deg == 12.5f && pkt.roll_deg == -30.0f, "pitch and roll copied");
  CHECK(pkt.flex_raw[0] == 1000 && pkt.flex_raw[4] == 3000, "flex values copied in finger order");
  CHECK(pkt.flags == 0, "imu ok: no flags");

  // receiver reads raw bytes so check the layout
  const uint8_t *b = (const uint8_t *)&pkt;
  CHECK(b[0] == 0x14 && b[1] == 0xEE, "magic is little endian at the start");
  CHECK(b[4] == 7 && b[5] == 0 && b[6] == 0 && b[7] == 0, "seq at bytes 4-7");
  CHECK(b[26] == 0, "flags is the last byte");

  radio_build_packet(&pkt, 8, 99.0f, 99.0f, flex, false);
  CHECK(pkt.flags & GLOVE_FLAG_IMU_FAILED, "imu failed: flag set");
  CHECK(pkt.pitch_deg == 0.0f && pkt.roll_deg == 0.0f, "imu failed: angles zeroed");
  CHECK(pkt.flex_raw[2] == 2000, "imu failed: flex still sent");

  const uint16_t reads[4] = {1000, 1002, 1001, 1003};
  CHECK(flex_average(reads, 4) == 1002, "averages 4 reads (rounded)");
  const uint16_t big[2] = {5000, 4095};
  CHECK(flex_average(big, 2) == 4095, "clamps to 4095");
  CHECK(flex_average(reads, 0) == 0, "no reads gives 0");

  TU_RESULT();
}

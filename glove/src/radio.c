#include <string.h>
#include "radio.h"

void radio_build_packet(GlovePacket *packet, uint32_t seq, float pitch_deg, float roll_deg,
                        const uint16_t flex_raw[GLOVE_FINGER_COUNT], bool imu_ok) {
  memset(packet, 0, sizeof *packet);  // unused flag bits have to be 0
  packet->magic = GLOVE_MAGIC;
  packet->version = GLOVE_VERSION;
  packet->finger_count = GLOVE_FINGER_COUNT;
  packet->seq = seq;

  // dont send garbage angles if the imu read failed
  packet->pitch_deg = imu_ok ? pitch_deg : 0.0f;
  packet->roll_deg = imu_ok ? roll_deg : 0.0f;
  if (!imu_ok) packet->flags |= GLOVE_FLAG_IMU_FAILED;

  for (int i = 0; i < GLOVE_FINGER_COUNT; i++) {
    packet->flex_raw[i] = flex_raw[i];
  }
}

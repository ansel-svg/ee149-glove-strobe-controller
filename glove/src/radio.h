// builds the packet the glove sends to the receiver. the actual esp_now_send part
// gets added once we have the glove
#ifndef RADIO_H
#define RADIO_H

#include <stdbool.h>
#include <stdint.h>
#include "glove_packet.h"

#ifdef __cplusplus
extern "C" {
#endif

// bump seq by 1 each send. imu_ok false = receiver skips it
void radio_build_packet(GlovePacket *packet, uint32_t seq, float pitch_deg, float roll_deg,
                        const uint16_t flex_raw[GLOVE_FINGER_COUNT], bool imu_ok);

#ifdef __cplusplus
}
#endif

#endif

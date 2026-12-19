// glove packets -> receiver's real intake code, makes sure they agree on the format
#include <string.h>
#include "tu.h"
#include "radio.h"
#include "imu.h"
#include "espnow_link.h"

int main(void) {
  const uint16_t flex[GLOVE_FINGER_COUNT] = {1000, 1100, 2900, 3000, 1200};
  GlovePacket sent, got;
  link_stats st;

  link_begin(false);  // no radio, just the queue

  ImuPose pose;
  imu_pose_init(&pose, (ImuMount){false, 1, 1, 1});
  ImuSample tilted = {{-0.70710678f, 0.0f, 0.70710678f}, {0.0f, 0.0f, 0.0f}};  // tilted up 45
  imu_pose_update(&pose, &tilted, 0.0f);
  radio_build_packet(&sent, 1, pose.pitch_deg, pose.roll_deg, flex, true);
  link_accept((const uint8_t *)&sent, sizeof sent);

  CHECK(packet_take(&got), "receiver accepts a glove packet");
  CHECK(got.seq == 1, "receiver sees the right seq");
  CHECK(got.pitch_deg > 44.5f && got.pitch_deg < 45.5f, "receiver sees pitch 45");
  CHECK(got.roll_deg > -0.5f && got.roll_deg < 0.5f, "receiver sees roll 0");
  CHECK(memcmp(got.flex_raw, flex, sizeof flex) == 0, "receiver sees all 5 flex values");

  // seq 2 skipped on purpose, receiver should count one gap
  radio_build_packet(&sent, 3, 0.0f, 0.0f, flex, true);
  link_accept((const uint8_t *)&sent, sizeof sent);
  CHECK(packet_take(&got) && got.seq == 3, "next packet gets through");
  link_stats_tick(&st);
  CHECK(st.received == 2 && st.rejected == 0, "receiver counted 2 good, 0 bad");
  CHECK(st.gaps == 1, "receiver noticed the missing seq");

  radio_build_packet(&sent, 4, 0.0f, 0.0f, flex, false);
  link_accept((const uint8_t *)&sent, sizeof sent);
  CHECK(!packet_take(&got), "receiver skips a packet with the imu failed flag");

  TU_RESULT();
}

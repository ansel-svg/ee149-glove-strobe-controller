// Hand pose from the MPU-6050: accelerometer + gyro -> pitch and roll, with a complementary
// filter. No hardware here, so the laptop tests can run it.
//
// The gyro follows the hand with no lag but drifts; the accelerometer never drifts but jumps
// while the hand accelerates. The filter takes the angle from the gyro and lets the
// accelerometer pull it back toward gravity with a time constant of IMU_FUSION_TAU_S.
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// How the sensor sits on the hand (the IMU_* fix-ups in glove_config.h). Sensor axes are
// swapped first (if swap_xy), then multiplied by the signs (+1 or -1).
typedef struct {
  bool swap_xy;
  int8_t x_sign, y_sign, z_sign;
} ImuMount;

// One reading, in sensor axes. accel: any units, only the direction is used. gyro: deg/s.
typedef struct {
  float accel[3];
  float gyro_dps[3];
} ImuSample;

typedef struct {
  // Read these. Flat hand = 0, 0.
  float pitch_deg;     // -90 .. 90
  float roll_deg;      // -180 .. 180
  bool gyro_ready;     // false until the gyro's zero-rate offset is measured; until then the
                       // angles come from the accelerometer alone
  float gyro_bias_dps[3];

  // Internal.
  ImuMount mount;
  bool started;
  float cal_sum[3], cal_min[3], cal_max[3];
  float cal_time_s;
  uint32_t cal_count;
} ImuPose;

void imu_pose_init(ImuPose *pose, ImuMount mount);

// Call once per reading. dt_s is the time since the last reading. The first reading, or one
// after a gap longer than IMU_MAX_GAP_S, restarts the angles from the accelerometer.
// The gyro's offset is measured from the first IMU_GYRO_CAL_S of readings in which the hand is
// still (each gyro axis stays within IMU_GYRO_STILL_DPS); motion restarts that window.
void imu_pose_update(ImuPose *pose, const ImuSample *sample, float dt_s);

#ifdef __cplusplus
}
#endif

#endif

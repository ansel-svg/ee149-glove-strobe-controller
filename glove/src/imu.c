#include <math.h>
#include "imu.h"
#include "glove_config.h"

#define RAD_TO_DEG_F (180.0f / 3.14159265f)
#define DEG_TO_RAD_F (3.14159265f / 180.0f)

static float wrap180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg <= -180.0f) deg += 360.0f;
  return deg;
}

// Sensor axes -> hand axes: swap, then signs.
static void mount_vector(const ImuMount *m, const float s[3], float h[3]) {
  float x = m->swap_xy ? s[1] : s[0];
  float y = m->swap_xy ? s[0] : s[1];
  h[0] = m->x_sign * x;
  h[1] = m->y_sign * y;
  h[2] = m->z_sign * s[2];
}

// Rotation rates need one more factor than the accelerometer. If the fix-ups mirror the axes
// (an odd number of sign flips, counting the swap as one), a turn reads backwards in the
// mirrored axes, so every rate flips too. Without this, a mount fixed with IMU_Z_SIGN -1 alone
// would integrate roll the wrong way.
static void mount_rates(const ImuMount *m, const float s[3], float h[3]) {
  mount_vector(m, s, h);
  int handedness = m->x_sign * m->y_sign * m->z_sign * (m->swap_xy ? -1 : 1);
  for (int i = 0; i < 3; i++) h[i] *= (float)handedness;
}

// Accelerometer-only angles from the direction of gravity. From the old glove-feature-clean
// branch; right when the hand is still, jumpy while it accelerates.
static void accel_angles(const float a[3], float *pitch_deg, float *roll_deg) {
  *pitch_deg = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD_TO_DEG_F;
  *roll_deg = atan2f(a[1], a[2]) * RAD_TO_DEG_F;
}

static void gyro_cal_restart(ImuPose *p, const float g[3]) {
  for (int i = 0; i < 3; i++) {
    p->cal_sum[i] = g[i];
    p->cal_min[i] = g[i];
    p->cal_max[i] = g[i];
  }
  p->cal_time_s = 0.0f;
  p->cal_count = 1;
}

// Averages the gyro over IMU_GYRO_CAL_S of stillness. Any axis moving more than
// IMU_GYRO_STILL_DPS starts the window again from this reading.
static void gyro_cal_add(ImuPose *p, const float g[3], float dt_s) {
  if (p->cal_count == 0) {
    gyro_cal_restart(p, g);
    return;
  }
  for (int i = 0; i < 3; i++) {
    float lo = g[i] < p->cal_min[i] ? g[i] : p->cal_min[i];
    float hi = g[i] > p->cal_max[i] ? g[i] : p->cal_max[i];
    if (hi - lo > IMU_GYRO_STILL_DPS) {
      gyro_cal_restart(p, g);
      return;
    }
  }
  for (int i = 0; i < 3; i++) {
    p->cal_sum[i] += g[i];
    if (g[i] < p->cal_min[i]) p->cal_min[i] = g[i];
    if (g[i] > p->cal_max[i]) p->cal_max[i] = g[i];
  }
  p->cal_count++;
  p->cal_time_s += dt_s;
  if (p->cal_time_s >= IMU_GYRO_CAL_S) {
    for (int i = 0; i < 3; i++) p->gyro_bias_dps[i] = p->cal_sum[i] / (float)p->cal_count;
    p->gyro_ready = true;
  }
}

void imu_pose_init(ImuPose *pose, ImuMount mount) {
  *pose = (ImuPose){0};
  pose->mount = mount;
}

void imu_pose_update(ImuPose *p, const ImuSample *s, float dt_s) {
  float a[3];
  mount_vector(&p->mount, s->accel, a);
  float acc_pitch, acc_roll;
  accel_angles(a, &acc_pitch, &acc_roll);

  // !(dt_s > 0) also catches NaN.
  bool gap = !p->started || !(dt_s > 0.0f) || dt_s > IMU_MAX_GAP_S;
  if (!p->gyro_ready) gyro_cal_add(p, s->gyro_dps, gap ? 0.0f : dt_s);
  if (gap || !p->gyro_ready) {
    p->pitch_deg = acc_pitch;
    p->roll_deg = acc_roll;
    p->started = true;
    return;
  }

  // Body rates in hand axes, offset removed.
  float raw[3], w[3];
  for (int i = 0; i < 3; i++) raw[i] = s->gyro_dps[i] - p->gyro_bias_dps[i];
  mount_rates(&p->mount, raw, w);

  // Body rates -> pitch and roll rates. accel_angles is yaw-pitch-roll order, so these are that
  // order's angle-rate equations. Near pitch +-90 roll has no meaning; skip its coupling term.
  float phi = p->roll_deg * DEG_TO_RAD_F;
  float theta = p->pitch_deg * DEG_TO_RAD_F;
  float cos_theta = cosf(theta);
  float pitch_rate = w[1] * cosf(phi) - w[2] * sinf(phi);
  float roll_rate = w[0];
  if (fabsf(cos_theta) > 0.1f) {
    roll_rate += (w[1] * sinf(phi) + w[2] * cosf(phi)) * sinf(theta) / cos_theta;
  }

  // Complementary filter: follow the gyro, and move k of the way toward the accelerometer.
  // k from the time constant keeps the behaviour the same at any sample rate.
  float k = dt_s / (IMU_FUSION_TAU_S + dt_s);
  float pitch = p->pitch_deg + pitch_rate * dt_s;
  pitch += k * (acc_pitch - pitch);
  if (pitch > 90.0f) pitch = 90.0f;
  if (pitch < -90.0f) pitch = -90.0f;
  // Roll can cross +-180 (hand upside down): blend the wrapped difference, not the raw angles.
  float roll = wrap180(p->roll_deg + roll_rate * dt_s);
  roll = wrap180(roll + k * wrap180(acc_roll - roll));

  p->pitch_deg = pitch;
  p->roll_deg = roll;
}

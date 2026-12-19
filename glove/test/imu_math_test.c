// checks the glove's pose module (imu.c) with simulated accel + gyro readings
#include <math.h>
#include "tu.h"
#include "imu.h"
#include "glove_config.h"

#define D2R (3.14159265f / 180.0f)
#define G 8192.0f   // accel counts per g at +-4 g
#define DT 0.005f   // 200 readings per second

static const ImuMount NO_FIXUPS = {false, 1, 1, 1};
static const float BIAS[3] = {1.5f, -2.0f, 0.7f};   // gyro zero-rate offset, deg/s

static int near(float a, float b, float tol) { return fabsf(a - b) < tol; }

static float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

// How the sensor physically sits on the hand: hand-axis vector -> what the sensor reads.
// All are real rotations, so accel and gyro go through the same function.
typedef void (*Physical)(const float h[3], float s[3]);
static void flat_mount(const float h[3], float s[3]) { s[0] = h[0]; s[1] = h[1]; s[2] = h[2]; }
static void upside_down(const float h[3], float s[3]) { s[0] = h[0]; s[1] = -h[1]; s[2] = -h[2]; }
static void turned_90(const float h[3], float s[3]) { s[0] = h[1]; s[1] = -h[0]; s[2] = h[2]; }

// What the MPU reads with the hand at (roll, pitch) and turning at (roll_rate, pitch_rate) deg/s.
static ImuSample reading(Physical phys, float roll, float pitch, float roll_rate, float pitch_rate) {
  float r = roll * D2R, t = pitch * D2R;
  float accel[3] = {-sinf(t) * G, sinf(r) * cosf(t) * G, cosf(r) * cosf(t) * G};
  float rates[3] = {roll_rate, pitch_rate * cosf(r), -pitch_rate * sinf(r)};
  ImuSample s;
  phys(accel, s.accel);
  phys(rates, s.gyro_dps);
  for (int i = 0; i < 3; i++) s.gyro_dps[i] += BIAS[i];
  return s;
}

static ImuSample accel_only(float ax, float ay, float az) {
  ImuSample s = {{ax, ay, az}, {0, 0, 0}};
  return s;
}

static void hold_still(ImuPose *p, Physical phys, float roll, float pitch, float secs) {
  int n = (int)(secs / DT + 0.5f);
  for (int i = 0; i < n; i++) {
    ImuSample s = reading(phys, roll, pitch, 0, 0);
    imu_pose_update(p, &s, DT);
  }
}

// Turns the hand at constant rates; returns the worst angle error along the way. roll_sign is
// -1 when the mounting fix-ups mirror roll (so the expected output roll is the negative).
static float turn(ImuPose *p, Physical phys, float roll, float pitch, float roll_rate,
                  float pitch_rate, float secs, float roll_sign) {
  float worst = 0.0f;
  int n = (int)(secs / DT + 0.5f);
  for (int i = 0; i < n; i++) {
    roll += roll_rate * DT;
    pitch += pitch_rate * DT;
    ImuSample s = reading(phys, roll, pitch, roll_rate, pitch_rate);
    imu_pose_update(p, &s, DT);
    float er = fabsf(wrap180(p->roll_deg - roll_sign * roll));
    float ep = fabsf(p->pitch_deg - pitch);
    if (er > worst) worst = er;
    if (ep > worst) worst = ep;
  }
  return worst;
}

int main(void) {
  ImuPose p;
  const float s45 = 0.70710678f;
  ImuSample s;

  // ---- first reading: angles straight from the accelerometer ----
  struct { float ax, ay, az, pitch, roll; const char *msg; } still[] = {
    {0, 0, G, 0, 0, "flat hand: pitch 0, roll 0"},
    {-G * s45, 0, G * s45, 45, 0, "fingers tilted up 45: pitch +45"},
    {G * s45, 0, G * s45, -45, 0, "fingers tilted down 45: pitch -45"},
    {0, G * s45, G * s45, 0, 45, "rolled 45 one way: roll +45"},
    {0, -G * 0.5f, G * 0.866f, 0, -30, "rolled 30 the other way: roll -30"},
    {-1 * s45, 0, 1 * s45, 45, 0, "units don't matter, only the direction"},
  };
  for (unsigned i = 0; i < sizeof still / sizeof still[0]; i++) {
    imu_pose_init(&p, NO_FIXUPS);
    s = accel_only(still[i].ax, still[i].ay, still[i].az);
    imu_pose_update(&p, &s, 0.0f);
    CHECK(near(p.pitch_deg, still[i].pitch, 0.5f) && near(p.roll_deg, still[i].roll, 0.5f), still[i].msg);
  }
  imu_pose_init(&p, NO_FIXUPS);
  s = accel_only(-G, 0, 0);
  imu_pose_update(&p, &s, 0.0f);
  CHECK(near(p.pitch_deg, 90, 0.5f), "pointing straight up: pitch 90");
  imu_pose_init(&p, NO_FIXUPS);
  s = accel_only(0, 0, 0);
  imu_pose_update(&p, &s, 0.0f);
  CHECK(!isnan(p.pitch_deg) && !isnan(p.roll_deg), "all zeros doesn't give NaN");

  // ---- gyro offset measured from stillness ----
  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 0.75f);
  CHECK(!p.gyro_ready, "gyro not ready after 0.75 s of stillness");
  hold_still(&p, flat_mount, 0, 0, 0.30f);
  CHECK(p.gyro_ready, "gyro ready after IMU_GYRO_CAL_S of stillness");
  CHECK(near(p.gyro_bias_dps[0], BIAS[0], 0.01f) && near(p.gyro_bias_dps[1], BIAS[1], 0.01f) &&
        near(p.gyro_bias_dps[2], BIAS[2], 0.01f), "measured offset matches the gyro's real offset");

  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 0.5f);
  s = reading(flat_mount, 0, 0, 10.0f, 0);   // a twitch
  imu_pose_update(&p, &s, DT);
  hold_still(&p, flat_mount, 0, 0, 0.75f);
  CHECK(!p.gyro_ready, "a twitch restarts the stillness window");
  hold_still(&p, flat_mount, 0, 0, 0.30f);
  CHECK(p.gyro_ready && near(p.gyro_bias_dps[0], BIAS[0], 0.01f), "ready a full window after the twitch, twitch not in the average");

  imu_pose_init(&p, NO_FIXUPS);
  for (int i = 0; i < 400; i++) {   // 2 s of a hand that never stops moving
    s = reading(flat_mount, 0, 0, (i % 2) ? 5.0f : -5.0f, 0);
    imu_pose_update(&p, &s, DT);
  }
  CHECK(!p.gyro_ready && near(p.roll_deg, 0, 0.01f), "never still: gyro unused, angles from the accelerometer");

  // ---- fusion ----
  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 1.1f);
  hold_still(&p, flat_mount, 0, 0, 10.0f);
  CHECK(near(p.pitch_deg, 0, 0.1f) && near(p.roll_deg, 0, 0.1f), "held still 10 s: offset removed, no drift");

  CHECK(turn(&p, flat_mount, 0, 0, 90.0f, 60.0f, 0.5f, 1) < 1.0f,
        "roll 90 deg/s and pitch 60 deg/s together: tracked within 1 deg the whole way");
  CHECK(turn(&p, flat_mount, 45, 30, -120.0f, 0, 0.5f, 1) < 1.0f,
        "fast roll back while pitched 30: tracked within 1 deg");

  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 1.1f);
  float worst = 0.0f;
  for (int i = 0; i < 8; i++) {   // 40 ms shove sideways at 0.5 g, no turning
    s = reading(flat_mount, 0, 0, 0, 0);
    s.accel[1] += 0.5f * G;
    imu_pose_update(&p, &s, DT);
    if (fabsf(p.roll_deg) > worst) worst = fabsf(p.roll_deg);
  }
  CHECK(worst < 3.0f, "40 ms sideways shove: roll moves < 3 deg (accel alone would jump 27 deg)");
  hold_still(&p, flat_mount, 0, 0, 1.0f);
  CHECK(near(p.roll_deg, 0, 0.5f), "after the shove: roll settles back to 0");

  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 1.1f);
  for (int i = 0; i < 4000; i++) {   // the offset creeps 1 deg/s after calibration, for 20 s
    s = reading(flat_mount, 0, 0, 0, 0);
    s.gyro_dps[0] += 1.0f;
    imu_pose_update(&p, &s, DT);
  }
  CHECK(fabsf(p.roll_deg) < 0.6f, "offset creeps 1 deg/s for 20 s: roll error stays under 0.6 deg (gyro alone: 20 deg)");

  // ---- mounting fix-ups apply to the gyro too ----
  imu_pose_init(&p, (ImuMount){false, 1, 1, -1});   // upside down, fixed with IMU_Z_SIGN -1 alone
  hold_still(&p, upside_down, 0, 0, 1.1f);
  CHECK(turn(&p, upside_down, 0, 0, 90.0f, 60.0f, 0.5f, -1) < 1.0f,
        "upside-down sensor, Z sign flip only (mirrored roll): gyro agrees with accel");
  imu_pose_init(&p, (ImuMount){true, -1, 1, 1});    // turned 90 on the hand: swap + X sign
  hold_still(&p, turned_90, 0, 0, 1.1f);
  CHECK(turn(&p, turned_90, 0, 0, 90.0f, 60.0f, 0.5f, 1) < 1.0f,
        "sensor turned 90 deg, swap + X sign: tracked within 1 deg");

  // ---- edges ----
  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 170, 0, 1.1f);
  CHECK(turn(&p, flat_mount, 170, 0, 100.0f, 0, 0.2f, 1) < 1.0f && near(p.roll_deg, -170, 1.0f),
        "roll through 180: wraps to -170 without swinging through 0");

  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 1.1f);
  int bad = 0;
  float pitch = 0;
  for (int i = 0; i < 100; i++) {   // fingers up past vertical
    pitch += 200.0f * DT;
    s = reading(flat_mount, 0, pitch, 0, 200.0f);
    imu_pose_update(&p, &s, DT);
    if (isnan(p.pitch_deg) || isnan(p.roll_deg) || fabsf(p.pitch_deg) > 90.0f) bad = 1;
  }
  CHECK(!bad, "pitching past vertical: no NaN, pitch stays within +-90");

  imu_pose_init(&p, NO_FIXUPS);
  hold_still(&p, flat_mount, 0, 0, 1.1f);
  s = reading(flat_mount, 0, 30, 0, 0);
  imu_pose_update(&p, &s, 0.5f);   // reading after a 0.5 s outage
  CHECK(near(p.pitch_deg, 30, 0.01f) && p.gyro_ready, "after a gap: restart from the accelerometer, gyro offset kept");
  imu_pose_update(&p, &s, NAN);
  CHECK(!isnan(p.pitch_deg) && near(p.pitch_deg, 30, 0.01f), "NaN dt counts as a gap");

  TU_RESULT();
}

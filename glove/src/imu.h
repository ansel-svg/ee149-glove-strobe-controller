// accel -> pitch/roll, no hardware so the laptop tests can run it
#ifndef IMU_H
#define IMU_H

#ifdef __cplusplus
extern "C" {
#endif

// any units work. flat hand = 0, 0. degrees out
void imu_angles(float ax, float ay, float az, float *pitch_deg, float *roll_deg);

#ifdef __cplusplus
}
#endif

#endif

// glove settings
#ifndef GLOVE_CONFIG_H
#define GLOVE_CONFIG_H

// one packet every 5 ms = 200/s. Faster sends mean less waiting between a hand movement and the
// next packet (2.5 ms on average instead of 10 ms at 50/s), and a finer step for the gyro filter.
#define GLOVE_SEND_PERIOD_MS 5

// reads per finger that get averaged into one flex value
#define FLEX_SAMPLES 4

// Flex sensor pins (GPIO numbers), in packet order thumb..pinky. -1 = not wired: that
// finger sends 0 and the receiver's calibration disables it.
// All must be ADC1 pins (GPIO 32-39); ADC2 pins read nothing while ESP-NOW is on.
// Thing Plus ESP32 WROOM (USB-C) labels: A2 = 34, A3 = 39, A4 = 36, A5 = 35.
#define FLEX_PIN_THUMB -1
#define FLEX_PIN_INDEX 34   // A2
#define FLEX_PIN_MIDDLE 39  // A3
#define FLEX_PIN_RING 36    // A4
#define FLEX_PIN_PINKY 35   // A5

// MPU-6050 I2C pins. Address 0x68 or 0x69 is found at startup.
// Moved off the board's SDA/SCL pins (21/22): the MPU never answered there on the glove
// board, but works on A0/A1. I2C is digital, so A0/A1 being ADC2 doesn't matter.
#define IMU_SDA_PIN 26  // A0
#define IMU_SCL_PIN 25  // A1

// I2C clock for the MPU. 100 kHz, same as tools/mpu_check_standalone: more forgiving of long
// jumper wires than 400 kHz, and still fast enough (one 14-byte accel + gyro read is about 2 ms of
// a 5 ms period). 400000 cuts that to about 0.5 ms if the wires allow it.
#define IMU_I2C_HZ 100000

// MPU-6050 low-pass filter (CONFIG register, DLPF_CFG). 2 = accel 94 Hz / gyro 98 Hz, about 3 ms
// of delay. The gyro fusion handles the jitter the old 21 Hz setting (4, 8.5 ms delay) was hiding.
#define IMU_DLPF_CFG 2

// Gyro fusion (src/imu.c).
//   IMU_FUSION_TAU_S    how fast the accelerometer pulls the angles back toward gravity. Longer
//                       hides more jitter from hand acceleration; shorter corrects gyro drift
//                       faster.
//   IMU_GYRO_CAL_S      stillness needed to measure the gyro's zero-rate offset at power-on.
//                       Until then the angles come from the accelerometer alone.
//   IMU_GYRO_STILL_DPS  most an axis may move (max - min, deg/s) and still count as still.
//   IMU_MAX_GAP_S       a longer gap between readings restarts the angles from the accelerometer.
#define IMU_FUSION_TAU_S 0.5f
#define IMU_GYRO_CAL_S 1.0f
#define IMU_GYRO_STILL_DPS 4.0f
#define IMU_MAX_GAP_S 0.1f

// IMU mounting fix-ups. Set these after the first run, using the debug print. The gyro follows
// whatever is set here (src/imu.c), so it needs no fix-ups of its own:
//   flat hand should read pitch ~0, roll ~0 (not ~180)  -> else IMU_Z_SIGN -1
//   fingers tilted up should make pitch go positive    -> else IMU_X_SIGN -1
//   pitch moves when you roll, roll moves when you tilt -> IMU_SWAP_XY 1
//   roll goes the opposite way to what you want         -> IMU_Y_SIGN -1
#define IMU_SWAP_XY 0
#define IMU_X_SIGN 1
#define IMU_Y_SIGN 1
#define IMU_Z_SIGN 1

// 1 = print readings to the Serial Monitor (115200 baud) every GLOVE_DEBUG_PERIOD_MS.
#define GLOVE_DEBUG_PRINT 1
#define GLOVE_DEBUG_PERIOD_MS 200

// Onboard blue STAT LED. Blinks while sending; stays on while the IMU is not answering.
#define GLOVE_LED_PIN 13

#endif

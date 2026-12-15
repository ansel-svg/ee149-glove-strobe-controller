// glove settings
#ifndef GLOVE_CONFIG_H
#define GLOVE_CONFIG_H

// one packet every 20 ms = 50/s, same rate as the receiver's test source
#define GLOVE_SEND_PERIOD_MS 20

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
// jumper wires than 400 kHz, and still fast enough (one read is about 1 ms of a 20 ms period).
#define IMU_I2C_HZ 100000

// IMU mounting fix-ups. Set these after the first run, using the debug print:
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

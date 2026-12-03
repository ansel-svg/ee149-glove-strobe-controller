// glove settings
#ifndef GLOVE_CONFIG_H
#define GLOVE_CONFIG_H

// one packet every 20 ms = 50/s, same rate as the receiver's test source
#define GLOVE_SEND_PERIOD_MS 20

// reads per finger that get averaged into one flex value
#define FLEX_SAMPLES 4

// TODO: flex pins and imu i2c pins, once we know how the glove is wired

#endif

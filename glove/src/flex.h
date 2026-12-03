// flex sensor helpers. the receiver does calibration and smoothing, so the glove
// just sends raw adc counts (0-4095 on the esp32)
#ifndef FLEX_H
#define FLEX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLEX_ADC_MAX 4095

// averages a few back to back reads of one finger to cut adc noise. clamps to FLEX_ADC_MAX
uint16_t flex_average(const uint16_t *samples, int count);

#ifdef __cplusplus
}
#endif

#endif

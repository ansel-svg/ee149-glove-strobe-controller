#include "flex.h"

uint16_t flex_average(const uint16_t *samples, int count) {
  if (samples == 0 || count <= 0) return 0;
  uint32_t sum = 0;
  for (int i = 0; i < count; i++) {
    sum += samples[i] > FLEX_ADC_MAX ? FLEX_ADC_MAX : samples[i];
  }
  return (uint16_t)((sum + count / 2) / count);  // rounds instead of always rounding down
}

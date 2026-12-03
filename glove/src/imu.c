#include <math.h>
#include "imu.h"

#define RAD_TO_DEG_F (180.0f / 3.14159265f)

void imu_angles(float ax, float ay, float az, float *pitch_deg, float *roll_deg) {
  // from the old glove-feature-clean branch. gets jumpy if you move fast
  *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
  *roll_deg = atan2f(ay, az) * RAD_TO_DEG_F;
}

// checks pitch/roll from made up accelerometer readings
#include <math.h>
#include "tu.h"
#include "imu.h"

static int near(float a, float b) { return fabsf(a - b) < 0.5f; }

int main(void) {
  float p, r;
  const float g = 9.81f;
  const float s45 = 0.70710678f;

  imu_angles(0, 0, g, &p, &r);
  CHECK(near(p, 0) && near(r, 0), "flat hand: pitch 0, roll 0");

  imu_angles(-g * s45, 0, g * s45, &p, &r);
  CHECK(near(p, 45) && near(r, 0), "fingers tilted up 45: pitch +45");

  imu_angles(g * s45, 0, g * s45, &p, &r);
  CHECK(near(p, -45) && near(r, 0), "fingers tilted down 45: pitch -45");

  imu_angles(0, g * s45, g * s45, &p, &r);
  CHECK(near(p, 0) && near(r, 45), "rolled 45 one way: roll +45");

  imu_angles(0, -g * 0.5f, g * 0.866f, &p, &r);
  CHECK(near(p, 0) && near(r, -30), "rolled 30 the other way: roll -30");

  imu_angles(-g, 0, 0, &p, &r);
  CHECK(near(p, 90), "pointing straight up: pitch 90");

  // units shouldn't matter, only the direction
  imu_angles(-1 * s45, 0, 1 * s45, &p, &r);
  CHECK(near(p, 45), "same answer in g instead of m/s^2");

  imu_angles(0, 0, 0, &p, &r);
  CHECK(!isnan(p) && !isnan(r), "all zeros doesn't give NaN");

  TU_RESULT();
}

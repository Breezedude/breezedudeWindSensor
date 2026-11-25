#pragma once
#include <math.h>

// atan2 in degrees, -180..180, to about 0.3 degrees: atan(z) ~ z * (45 + 15.64 (1 - z))
// degrees for 0 <= z <= 1, folded into the octant the vector lies in. atan2f()
// from the C library cost 0.9 kB for a direction reported in whole degrees.
static inline float atan2_deg(float y, float x){
  const float ax = fabsf(x), ay = fabsf(y);
  if(ax == 0.0f && ay == 0.0f){ return 0.0f; }
  const bool steep = ay > ax;
  const float z = steep ? ax / ay : ay / ax;
  float a = z * (45.0f + 15.64f * (1.0f - z));
  if(steep){ a = 90.0f - a; }
  if(x < 0.0f){ a = 180.0f - a; }
  return y < 0.0f ? -a : a;
}

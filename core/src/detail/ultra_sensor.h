/* ultra_sensor.h — range-sample reduction (C++ internal helper).
 *
 * Transcribes ultra_mapper.hpp medianRange() so the adapter / fake-HAL can reduce raw
 * multi-sample ultrasonic readings to the ONE number the core expects, honouring the
 * docs/09 §4.3 sentinels. In the port the HAL normally supplies the reduced value
 * itself; this is the canonical reducer for users who pass raw samples.
 *
 * Semantics (identical to the sim):
 *   - non-finite samples are ignored
 *   - a sample <= ULTRA_RANGE_MIN_VALID_M (0.02 m) is a wall-clip (counted, not valued)
 *   - if any valid samples: return the upper-median (sorted[count/2])
 *   - else if any wall-clips: return ULTRA_RANGE_WALL_M (0.01 m)
 *   - else: return ULTRA_RANGE_OPEN_M (10.0 m)  ["nothing in range / open"]
 *
 * Allocation-free (fixed scratch). Ultrasonic scans are a handful of samples; the cap
 * is far above that. If more than CAP valid samples are passed, extras beyond CAP are
 * dropped (would only matter for non-ultrasonic inputs).
 */
#ifndef ULTRA_SENSOR_H
#define ULTRA_SENSOR_H

#include "ultra_types.h"
#include <cmath>

inline float ultraReduceRange(const float *ranges, int n) {
  constexpr int CAP = 32;
  float v[CAP];
  int m = 0;
  int close = 0;
  for (int i = 0; i < n; ++i) {
    const float r = ranges[i];
    if (!std::isfinite(r))
      continue;
    if (r <= ULTRA_RANGE_MIN_VALID_M) {
      ++close;
      continue;
    }
    if (m < CAP) { /* insertion sort, ascending, to find the median element */
      int j = m - 1;
      while (j >= 0 && v[j] > r) {
        v[j + 1] = v[j];
        --j;
      }
      v[j + 1] = r;
      ++m;
    }
  }
  if (m > 0)
    return v[m / 2];
  if (close > 0)
    return ULTRA_RANGE_WALL_M;
  return ULTRA_RANGE_OPEN_M;
}

#endif /* ULTRA_SENSOR_H */

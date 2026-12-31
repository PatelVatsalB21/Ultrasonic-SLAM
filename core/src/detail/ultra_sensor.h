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

static constexpr int ULTRA_WALL_MAX_SAMPLES = 32;

struct UltraSideSample {
  double odom;
  double dist;
};

/* Median of finite in-range echoes (< open_cap) when available so single
 * open-space timeouts or outliers cannot corrupt range estimates. */
inline double ultraMedianValidRange(const double *arr, int count) {
  if (count <= 0)
    return (double)ULTRA_RANGE_OPEN_M;
  double fin[ULTRA_WALL_MAX_SAMPLES], all[ULTRA_WALL_MAX_SAMPLES];
  const int n = (count > ULTRA_WALL_MAX_SAMPLES) ? ULTRA_WALL_MAX_SAMPLES : count;
  int nf = 0;
  const double open_cap = (double)ULTRA_RANGE_OPEN_M - 0.05;
  for (int i = 0; i < n; ++i) {
    all[i] = arr[i];
    if (arr[i] < open_cap)
      fin[nf++] = arr[i];
  }
  double *use = (nf > 0) ? fin : all;
  const int nu = (nf > 0) ? nf : n;
  for (int i = 0; i < nu - 1; ++i) {
    for (int j = i + 1; j < nu; ++j) {
      if (use[j] < use[i]) {
        const double t = use[i];
        use[i] = use[j];
        use[j] = t;
      }
    }
  }
  return use[nu / 2];
}

/* Hardened per-block range estimator for tryWallSnap: rejects sparse/stale/noisy
 * blocks and doorway/corner edges, returning the median of agreeing inliers. */
inline bool ultraStableWallSample(const UltraSideSample *samples, int count, double latest_odom,
                                  double lookback_m, double &med_out) {
  if (count < 3)
    return false;
  if ((latest_odom - samples[count - 1].odom) > 0.20)
    return false;

  double vals[ULTRA_WALL_MAX_SAMPLES];
  UltraSideSample win[ULTRA_WALL_MAX_SAMPLES];
  int k = 0;
  for (int i = 0; i < count; ++i) {
    if ((latest_odom - samples[i].odom) <= lookback_m) {
      win[k] = samples[i];
      vals[k] = samples[i].dist;
      k++;
    }
  }
  if (k < 3)
    return false;
  /* Reject doorway/corner step transitions right before commit. */
  if (std::fabs(win[k - 1].dist - win[k - 2].dist) > 0.08)
    return false;

  for (int i = 0; i < k - 1; ++i) {
    for (int j = i + 1; j < k; ++j) {
      if (vals[j] < vals[i]) {
        const double t = vals[i];
        vals[i] = vals[j];
        vals[j] = t;
      }
    }
  }
  const double med = (k & 1) ? vals[k / 2] : 0.5 * (vals[k / 2 - 1] + vals[k / 2]);

  double inliers[ULTRA_WALL_MAX_SAMPLES];
  int ni = 0;
  for (int i = 0; i < k; ++i) {
    if (std::fabs(win[i].dist - med) <= 0.05) {
      inliers[ni++] = win[i].dist;
    }
  }
  if (ni < 3 || (ni * 3) < (k * 2))
    return false;

  for (int i = 0; i < ni - 1; ++i) {
    for (int j = i + 1; j < ni; ++j) {
      if (inliers[j] < inliers[i]) {
        const double t = inliers[i];
        inliers[i] = inliers[j];
        inliers[j] = t;
      }
    }
  }
  med_out = (ni & 1) ? inliers[ni / 2] : 0.5 * (inliers[ni / 2 - 1] + inliers[ni / 2]);
  return true;
}

#endif /* ULTRA_SENSOR_H */

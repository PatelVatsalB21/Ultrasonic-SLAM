/* ultra_hal.h — Hardware Abstraction Layer for the Ultrasonic-SLAM core.
 *
 * The core deals with DATA, not hardware. The user supplies these callbacks; the
 * user owns all pin reading, pulse timing, and unit conversion. This is what makes
 * "2 encoders or 4", "HC-SR04 or LM393 or anything" work for free.
 *
 * Units: metres and radians. See docs/09 §4 (sensors) and §5 (odometry/heading).
 */
#ifndef ULTRA_HAL_H
#define ULTRA_HAL_H

#include "ultra_types.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ultra_hal_s {
  /* Distance for one logical sensor, in METRES, already converted from raw pulses.
   * MUST be non-blocking — return the most recent cached reading. Do NOT call a
   * blocking pulseIn() here (5 sensors x ~25 ms timeout would break the tick rate;
   * docs/09 §8). Honour the ULTRA_RANGE_* sentinels (ultra_types.h). */
  float (*read_distance_m)(void *user, ultra_sensor_id_t sensor);

  /* Fused heading in RADIANS, normalised to (-pi, pi], CCW positive (REP-103 / sim
   * convention). User fuses encoder + gyro and supplies the result (docs/09 §5). */
  float (*read_yaw_rad)(void *user);

  /* SIGNED accumulated forward distance in METRES since power-on: increases when driving
   * forward, DECREASES in reverse (it is the integral of body-forward velocity along the
   * heading, NOT a path length). The core diffs this to get the per-tick increment ds, so
   * the sign is required for reverse moves to integrate correctly. On hardware this is
   * (signed d_ticks * metres_per_tick) from a direction-aware encoder. RTF-independent. */
  float (*read_odom_m)(void *user);

  /* Drive command sink. linear in m/s, angular in rad/s (CCW+). The core calls this
   * each tick; on the ESP32 the user maps it to motor PWM (with motor trim). */
  void (*set_velocity)(void *user, float linear_mps, float angular_radps);

  /* Optional log sink (may be NULL). Replaces the sim's per-line file writes — on the
   * ESP32 this streams to the web/server (docs/15 §3A). MUST be non-blocking and must
   * NOT allocate; the core passes a pre-formatted, null-terminated line. */
  void (*log_line)(void *user, const char *line);

  /* ── HYBRID mapping (docs/19) — optional, may be NULL ─────────────────────────────
   * map_chunk: a band line was evicted → stream it to the server. (gx,gy) = global coord of the
   * first cell; horiz=true → a row of n cells at increasing x, else a column at increasing y;
   * vals = n cell values (0/1/2). The adapter packs this into a map_chunk (docs/19 §7).
   * hybrid_can_send: back-pressure — return false when the outbound/unacked buffer is full or the
   * link is down; the core then PAUSES the sweep (no cell is produced that can't be sent). */
  void (*map_chunk)(void *user, int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals);
  bool (*hybrid_can_send)(void *user);

  /* Optional region-fetch (docs/19 §5). When set, the core repopulates a re-entering band line
   * from the server, which makes wider-than-band mapping + re-entry correct. Fill out[n] with the
   * cell values (0/1/2; UNKNOWN for never-seen) and return true when ready; return false if not yet
   * (the core pauses the sweep and retries — the user should have sent a region_request meanwhile).
   * When NULL the band is vertical-only (band_cols must exceed the room's X-span). */
  bool (*region_fetch)(void *user, int32_t gx, int32_t gy, bool horiz, int32_t n, uint8_t *out);

  /* Opaque user context pointer passed as the first argument to every HAL callback above. */
  void *user;
} ultra_hal_t;

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* ULTRA_HAL_H */

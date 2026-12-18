#include "ultra_api.h"
#include <cstdio>

namespace {

struct RobotCtx {
  float yaw_rad = 0.0f;
  float odom_m = 0.0f;
};

float hal_read_distance_m(void * /*user*/, ultra_sensor_id_t /*sensor*/) {
  return ULTRA_RANGE_OPEN_M;
}

float hal_read_yaw_rad(void *user) {
  return static_cast<RobotCtx *>(user)->yaw_rad;
}

float hal_read_odom_m(void *user) {
  return static_cast<RobotCtx *>(user)->odom_m;
}

void hal_set_velocity(void * /*user*/, float /*linear_mps*/, float /*angular_radps*/) {}

void hal_log_line(void * /*user*/, const char *line) {
  std::printf("%s\n", line);
}

} // namespace

int main(void) {
  std::printf("Ultrasonic-SLAM v%s minimal HAL example\n", ULTRA_SLAM_VERSION_STR);

  ultra_config_t cfg;
  if (!ultra_config_default(&cfg)) {
    return 1;
  }
  cfg.map_size = 32;
  cfg.oneblock_dist_m = 0.30f;

  RobotCtx robot;
  ultra_hal_t hal{};
  hal.user            = &robot;
  hal.read_distance_m = hal_read_distance_m;
  hal.read_yaw_rad    = hal_read_yaw_rad;
  hal.read_odom_m     = hal_read_odom_m;
  hal.set_velocity    = hal_set_velocity;
  hal.log_line        = hal_log_line;

  if (!ultra_begin(&cfg, &hal)) {
    return 1;
  }
  if (!ultra_map_alloc(cfg.map_size)) {
    return 1;
  }

  ultra_set_mode(ULTRA_MODE_MAP_OFFLINE);
  for (int tick = 0; tick < 5; ++tick) {
    ultra_update();
  }

  ultra_status_t st{};
  if (!ultra_get_status(&st)) {
    return 1;
  }
  std::printf("State=%s cell=(%d,%d) map=%ux%u front=%.2fm cmd=(%.2f,%.2f)\n",
              ultra_state_name(st.state), (int)st.cell_x, (int)st.cell_y,
              (unsigned)st.map_w, (unsigned)st.map_h,
              (double)st.us_m[US_FRONT], (double)st.cmd_lin, (double)st.cmd_ang);

  ultra_map_free();
  return 0;
}

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "ultra_api.h"
#include "ultra_hal.h"
#include "ultra_map_sim/ros_hal_helpers.hpp"
#include "ultra_map_sim/ros_json.hpp"
#include "ultra_map_sim/ros_ws_codec.hpp"

using namespace ultra_ros;

namespace {

int g_pass = 0;
#define CHECK(cond)                                                                                \
  do {                                                                                             \
    if (!(cond)) {                                                                                 \
      std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond);                                 \
      return 1;                                                                                    \
    }                                                                                              \
    ++g_pass;                                                                                      \
  } while (0)

std::string buildMaskedWsFrame(uint8_t opcode, const std::string &payload) {
  std::string f;
  f.push_back(static_cast<char>(0x80u | opcode));
  const uint8_t mask[4] = {0x37, 0xFA, 0x21, 0x3D};
  if (payload.size() < 126) {
    f.push_back(static_cast<char>(0x80u | payload.size()));
  } else {
    f.push_back(static_cast<char>(0x80u | 126));
    f.push_back(static_cast<char>((payload.size() >> 8) & 0xFFu));
    f.push_back(static_cast<char>(payload.size() & 0xFFu));
  }
  f.append(reinterpret_cast<const char *>(mask), 4);
  for (size_t i = 0; i < payload.size(); ++i) {
    f.push_back(static_cast<char>(static_cast<uint8_t>(payload[i]) ^ mask[i & 3]));
  }
  return f;
}

}  // namespace

int main() {
  // 1. JSON serialization / parsing & config round-trip
  {
    ultra_config_t cfg{};
    CHECK(ultra_config_default(&cfg));
    cfg.speed_mps = 0.42f;
    cfg.map_size = 64;
    cfg.wall_snap_front = true;

    const std::string dump = configToJson(cfg).dump();
    JsonVal parsed;
    CHECK(JsonVal::parse(dump, parsed));
    CHECK(parsed.isObject());
    CHECK(std::fabs(parsed.getDouble("speed_mps", 0.0) - 0.42) < 1e-4);
    CHECK(parsed.getInt("map_size", 0) == 64);
    CHECK(parsed.getBool("wall_snap_front", false) == true);
    CHECK(parsed.find("motor_fl_min_pwm") == nullptr);  // ESP32 hardware fields omitted

    // Check unit normalization (degrees input -> radians, creep clamping)
    JsonVal patch = JsonVal::object();
    patch["yaw_tolerance"] = JsonVal::number(1.5);      // deg (> 0.5 -> rad)
    patch["turn_creep_zone"] = JsonVal::number(15.0);   // deg (> pi -> rad)
    patch["turn_max_vel"] = JsonVal::number(1.0);
    patch["turn_creep_vel"] = JsonVal::number(0.9);     // > 0.5 * turn_max_vel -> clamped
    jsonToConfig(patch, cfg);
    CHECK(std::fabs(cfg.yaw_tolerance - (1.5f * 3.14159265f / 180.0f)) < 1e-4f);
    CHECK(std::fabs(cfg.turn_creep_zone - (15.0f * 3.14159265f / 180.0f)) < 1e-4f);
    CHECK(std::fabs(cfg.turn_creep_vel - 0.5f) < 1e-5f);

    const JsonVal exp = configExportJson(cfg);
    CHECK(exp.find("config") != nullptr);
    CHECK(exp.getString("c_initializer").find(".map_size = 64") != std::string::npos);
  }

  // 2. WebSocket RFC 6455 handshake + frame codec + HTTP parser
  {
    // Official RFC 6455 section 1.3 vector
    CHECK(computeWsAcceptKey("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");

    std::string raw_http =
        "POST /map/upload?v=1 HTTP/1.1\r\n"
        "Host: localhost:8081\r\n"
        "Content-Length: 11\r\n"
        "\r\n"
        "###\n#.#\n###";
    HttpRequest req;
    CHECK(tryParseHttpRequest(raw_http, req) == ParseStatus::kOk);
    CHECK(req.method == "POST");
    CHECK(req.path == "/map/upload");
    CHECK(req.body == "###\n#.#\n###");
    CHECK(raw_http.empty());

    std::string ws_rx = buildMaskedWsFrame(0x1u, "{\"type\":\"hello\",\"client_id\":\"c1\"}");
    WsFrame frame;
    CHECK(tryDecodeWsFrame(ws_rx, frame) == ParseStatus::kOk);
    CHECK(frame.fin == true);
    CHECK(frame.opcode == 0x1u);
    CHECK(frame.payload == "{\"type\":\"hello\",\"client_id\":\"c1\"}");

    // 16-bit extended length client frame (>125 bytes)
    const std::string long_msg(200, 'A');
    std::string ws_long = buildMaskedWsFrame(0x1u, long_msg);
    CHECK(tryDecodeWsFrame(ws_long, frame) == ParseStatus::kOk);
    CHECK(frame.payload == long_msg);

    const std::string srv_frame = encodeWsFrame(0x1u, "hi");
    CHECK(static_cast<uint8_t>(srv_frame[0]) == 0x81u);
    CHECK(static_cast<uint8_t>(srv_frame[1]) == 2u);
    CHECK(srv_frame.substr(2) == "hi");
  }

  // 3. ROS HAL sensor reduction, quaternion yaw, odom projection, drive shaping
  {
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float open_scan[5] = {inf, nan, 5.0f, inf, inf};
    CHECK(std::fabs(reduceScanRanges(open_scan, 5, 0.02f, 4.0f) - 10.0f) < 1e-4f);

    const float hit_scan[5] = {inf, 1.25f, 0.42f, 0.60f, inf};
    CHECK(std::fabs(reduceScanRanges(hit_scan, 5, 0.02f, 4.0f) - 0.42f) < 1e-4f);

    const float touch_scan[3] = {0.01f, inf, inf};
    CHECK(std::fabs(reduceScanRanges(touch_scan, 3, 0.02f, 4.0f) - ULTRA_RANGE_WALL_M) < 1e-4f);

    // 90 deg CCW quaternion: z = sin(pi/4), w = cos(pi/4)
    const double s45 = std::sin(kPi / 4.0);
    const double c45 = std::cos(kPi / 4.0);
    CHECK(std::fabs(quatToYawRad(0.0, 0.0, s45, c45) - (kPi / 2.0)) < 1e-6);

    // Odom forward vs reverse along +Y heading
    CHECK(std::fabs(forwardOdomDeltaM(0.0, 0.30, kPi / 2.0) - 0.30) < 1e-6);
    CHECK(std::fabs(forwardOdomDeltaM(0.0, -0.30, kPi / 2.0) - (-0.30)) < 1e-6);

    // Inline steering gate
    float lin = 0.0f, ang = 0.0f;
    shapeVelocityCmd(0.5f, 0.25f, false, 1.0f, 1.0f, lin, ang);
    CHECK(std::fabs(lin - 0.5f) < 1e-5f && std::fabs(ang) < 1e-5f);
    shapeVelocityCmd(0.0f, 0.50f, false, 1.0f, 1.0f, lin, ang);
    CHECK(std::fabs(ang - 0.50f) < 1e-5f);
    shapeVelocityCmd(0.5f, 0.25f, true, 1.0f, 1.0f, lin, ang);
    CHECK(std::fabs(ang - 0.25f) < 1e-5f);
  }

  // 4. Calib primitive & core C API smoke integration
  {
    ultra_config_t cfg{};
    CHECK(ultra_config_default(&cfg));
    cfg.map_size = 16;

    static float g_ranges[US_COUNT] = {10.0f, 10.0f, 10.0f, 10.0f, 10.0f};
    static float g_yaw = 0.0f;
    static float g_odom = 0.0f;
    ultra_hal_t hal{};
    hal.read_distance_m = [](void *, ultra_sensor_id_t id) { return g_ranges[id]; };
    hal.read_yaw_rad = [](void *) { return g_yaw; };
    hal.read_odom_m = [](void *) { return g_odom; };
    hal.set_velocity = [](void *, float, float) {};
    hal.log_line = [](void *, const char *) {};
    hal.map_chunk = [](void *, int32_t, int32_t, bool, int32_t, const uint8_t *) {};
    hal.hybrid_can_send = [](void *) { return true; };

    CHECK(ultra_begin(&cfg, &hal));
    CHECK(ultra_map_alloc(cfg.map_size));
    ultra_set_mode(ULTRA_MODE_MAP_OFFLINE);
    ultra_update();

    ultra_status_t st{};
    CHECK(ultra_get_status(&st));
    CHECK(st.mode == ULTRA_MODE_MAP_OFFLINE);

    uint16_t w = 0, h = 0;
    const uint8_t *packed = ultra_get_grid_packed(&w, &h);
    CHECK(packed != nullptr && w == 16 && h == 16);

    MapDeltaTracker dt;
    const auto msgs = dt.collectDeltaMessages(packed, w, h);
    CHECK(!msgs.empty());
    CHECK(dt.collectDeltaMessages(packed, w, h).empty());  // no changes on 2nd poll

    // Hybrid cache check
    HybridGridCache hc;
    hc.begin();
    const uint8_t row[3] = {CELL_WALL, CELL_FREE, CELL_WALL};
    hc.applyChunk(0, 0, true, 3, row);
    hc.finish();
    const std::string asc = hc.toAscii();
    CHECK(asc.find("#.#") != std::string::npos);

    // Calib move_one_block
    CalibPrimitiveController calib;
    CHECK(calib.start("move_one_block", 0.0f, 0.0f, 0.0, cfg));
    float cl = 0.0f, ca = 0.0f;
    std::string msg;
    CHECK(!calib.step(0.10f, 0.0f, 0.5, cfg, cl, ca, msg));
    CHECK(cl > 0.0f);
    CHECK(calib.step(0.30f, 0.0f, 1.0, cfg, cl, ca, msg));
    CHECK(!calib.active());

    ultra_map_free();
  }

  // 5. Hybrid mapping (region_fetch + external EXPLORE_UNKNOWN) & Hybrid Nav (100x100 on 17x17)
  {
    static HybridGridCache s_cache;
    static float s_ranges[US_COUNT] = {10.0f, 10.0f, 10.0f, 10.0f, 10.0f};
    static float s_yaw = 0.0f;
    static float s_odom = 0.0f;
    static float s_lin = 0.0f, s_ang = 0.0f;

    ultra_config_t cfg{};
    CHECK(ultra_config_default(&cfg));
    cfg.corner_align_enable = false;
    cfg.explore_unknown_enabled = true;
    cfg.wait_scan_ticks = 1;
    cfg.obstacle_confirm_ticks = 1;
    cfg.turn_stable_ticks = 1;
    cfg.turn_creep_zone = 0.18f;
    cfg.turn_creep_vel = 0.25f;

    ultra_hal_t hal{};
    hal.user = &s_cache;
    hal.read_distance_m = [](void *, ultra_sensor_id_t id) { return s_ranges[id]; };
    hal.read_yaw_rad = [](void *) { return s_yaw; };
    hal.read_odom_m = [](void *) { return s_odom; };
    hal.set_velocity = [](void *, float l, float a) { s_lin = l; s_ang = a; };
    hal.log_line = [](void *, const char *) {};
    hal.map_chunk = [](void *u, int32_t gx, int32_t gy, bool horiz, int32_t n, const uint8_t *vals) {
      static_cast<HybridGridCache *>(u)->applyChunk(gx, gy, horiz, n, vals);
    };
    hal.hybrid_can_send = [](void *) { return true; };
    hal.region_fetch = [](void *u, int32_t gx, int32_t gy, bool horiz, int32_t n, uint8_t *out) {
      return static_cast<HybridGridCache *>(u)->fetchLine(gx, gy, horiz, n, out);
    };

    s_cache.begin();
    CHECK(ultra_begin(&cfg, &hal));
    CHECK(ultra_hybrid_begin(8));  // tiny 8x3 band to force horizontal scrolling!

    // Drive forward 10 cells along +X (> 8 cols) -> triggers horizontal scroll via region_fetch
    s_ranges[US_FRONT] = 10.0f;
    s_ranges[US_LEFT] = 0.25f;
    s_ranges[US_RIGHT] = 0.25f;
    s_yaw = 0.0f;
    s_odom = 0.0f;
    for (int t = 0; t < 160; ++t) {
      ultra_update();
      s_odom += s_lin * 0.05f;
    }
    CHECK(!ultra_hybrid_too_wide());  // region_fetch prevented tooWide on 8-col band!
    // Verify row-start wall at (-1, 0) was marked at block 1 before scrolling out of 8-col band
    uint8_t start_wall = CELL_UNKNOWN;
    CHECK(s_cache.fetchLine(-1, 0, true, 1, &start_wall));
    CHECK(start_wall == CELL_WALL);

    // Hit front wall + side blocked -> enters FIND_SPACE -> far wall -> EXPLORE_UNKNOWN
    s_ranges[US_FRONT] = 0.15f;
    bool got_explore_req = false;
    bool sent_explore_path = false;
    for (int t = 0; t < 400; ++t) {
      ultra_update();
      if (s_ang != 0.0f) s_yaw += s_ang * 0.05f;
      if (s_lin != 0.0f) s_odom += s_lin * 0.05f;
      if (!got_explore_req) {
        if (std::fabs(std::fabs(s_yaw) - 3.14159f) < 0.2f) {
          s_ranges[US_FRONT] = (t > 80) ? 0.15f : 10.0f;
        }
      } else {
        s_ranges[US_FRONT] = 10.0f;
        s_ranges[US_LEFT] = 10.0f;
        s_ranges[US_RIGHT] = 10.0f;
      }
      int32_t egx = 0, egy = 0, edir = -1;
      float efront = 0.0f;
      if (ultra_hybrid_explore_needs_plan(&egx, &egy, &edir, &efront)) {
        if (!sent_explore_path) {
          got_explore_req = true;
          sent_explore_path = true;
          const int32_t path[4] = {egx, egy, egx + 1, egy};
          CHECK(ultra_hybrid_set_explore_path(path, 2));
        } else {
          ultra_hybrid_set_explore_done();
          ultra_update();
          break;
        }
      }
    }
    CHECK(got_explore_req);
    ultra_status_t mstat{};
    CHECK(ultra_get_status(&mstat));
    CHECK(std::string(ultra_state_name(mstat.state)) == "STOPPED");

    // Now test Hybrid Navigation on a 100x100 virtual map with a 17x17 local window
    CHECK(ultra_nav_hybrid_begin(100, 100, 8));
    CHECK(ultra_nav_is_hybrid());
    ultra_set_mode(ULTRA_MODE_NAV);

    s_yaw = 0.0f;
    s_odom = 0.0f;
    s_ranges[US_FRONT] = 10.0f;
    s_ranges[US_LEFT] = 10.0f;
    s_ranges[US_RIGHT] = 10.0f;
    s_ranges[US_FRONT_LEFT] = 10.0f;
    s_ranges[US_FRONT_RIGHT] = 10.0f;
    ultra_update();

    CHECK(ultra_nav_set_position(10, 10, 0.0f));
    int32_t wcx = 0, wcy = 0, wr = 0;
    CHECK(ultra_nav_hybrid_needs_window(&wcx, &wcy, &wr));
    CHECK(wcx == 10 && wcy == 10 && wr == 8);

    std::vector<uint8_t> win(17 * 17, static_cast<uint8_t>(CELL_FREE));
    // Place mapped walls adjacent to (10,10) at (10,9) and (9,10)
    win[7 * 17 + 8] = static_cast<uint8_t>(CELL_WALL);
    win[8 * 17 + 7] = static_cast<uint8_t>(CELL_WALL);
    ultra_nav_hybrid_set_window(wcx, wcy, wr, win.data());
    CHECK(!ultra_nav_hybrid_needs_window(&wcx, &wcy, &wr));

    CHECK(ultra_nav_target_valid(85, 85));
    CHECK(ultra_nav_set_target(85, 85));

    int32_t pm = 0, pcx = 0, pcy = 0, ptx = 0, pty = 0;
    CHECK(ultra_nav_hybrid_needs_plan(&pm, &pcx, &pcy, &ptx, &pty));
    CHECK(pm == 1 && pcx == 10 && pcy == 10 && ptx == 85 && pty == 85);

    // Feed short 2-step path (10,10)->(11,10)->(12,10), trigger corner/diag obstacle before (11,10)
    const int32_t p1[6] = {10, 10, 11, 10, 12, 10};
    CHECK(ultra_nav_hybrid_set_path(p1, 3, 12, 10));
    ultra_update();
    ultra_update();  // enters MOVING

    // Dynamic/corner obstacle triggers diag_emerg even while US_FRONT/US_RIGHT remain large
    s_ranges[US_FRONT_RIGHT] = 0.08f;
    ultra_update();  // OBSTACLE_DETECTED
    ultra_update();  // stateObstacleDetected -> REPLANNING

    int32_t ux = 0, uy = 0;
    uint8_t uv = 0;
    CHECK(ultra_nav_hybrid_take_cell_update(&ux, &uy, &uv));
    CHECK(ux == 11 && uy == 10 && uv == CELL_WALL);
    // Must NOT emit WALL->FREE for (11,10) or adjacent mapped wall (10,9)
    CHECK(!ultra_nav_hybrid_take_cell_update(&ux, &uy, &uv));
    CHECK(ultra_nav_hybrid_needs_plan(&pm, &pcx, &pcy, &ptx, &pty));

    // Replan around obstacle: (10,10) -> (10,11) -> (11,11) and arrive
    s_ranges[US_FRONT_RIGHT] = 10.0f;
    const int32_t p2[6] = {10, 10, 10, 11, 11, 11};
    CHECK(ultra_nav_hybrid_set_path(p2, 3, 11, 11));
    for (int t = 0; t < 250; ++t) {
      ultra_update();
      s_yaw += s_ang * 0.05f;
      s_odom += s_lin * 0.05f;
      if (ultra_nav_hybrid_needs_window(&wcx, &wcy, &wr)) {
        ultra_nav_hybrid_set_window(wcx, wcy, wr, win.data());
      }
      ultra_status_t nst{};
      ultra_get_status(&nst);
      if (!nst.nav_active && std::string(ultra_nav_state_name(nst.state)) == "IDLE") break;
    }
    CHECK(ultra_nav_take_event() == 1);

    // JSON helper sanity checks
    CHECK(buildRegionRequestJson(1, -2, 3, true, 8).dump().find("\"region_request\"") != std::string::npos);
    CHECK(buildExplorePlanRequestJson(2, 5, 6, 0, 2.5f).dump().find("\"explore_plan_request\"") != std::string::npos);
    CHECK(buildNavWindowRequestJson(3, 10, 10, 8).dump().find("\"nav_window_request\"") != std::string::npos);
    CHECK(buildNavPlanRequestJson(4, 1, 10, 10, 85, 85).dump().find("\"nav_plan_request\"") != std::string::npos);
    CHECK(buildNavCellUpdateJson(11, 10, 2).dump().find("\"nav_cell_update\"") != std::string::npos);

    ultra_nav_free();
  }

  std::printf("PASS ultra_ros_helpers_test (%d assertions)\n", g_pass);
  return 0;
}

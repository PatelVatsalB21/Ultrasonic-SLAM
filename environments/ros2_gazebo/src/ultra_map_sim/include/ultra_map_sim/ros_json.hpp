#ifndef ULTRA_MAP_SIM_ROS_JSON_HPP
#define ULTRA_MAP_SIM_ROS_JSON_HPP

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "ultra_config.h"
#include "ultra_status.h"
#include "ultra_types.h"

namespace ultra_ros {

/* ── Minimal self-contained JSON value/parser/serializer ──────────────────────── */

class JsonVal {
public:
  enum Type { kNull, kBool, kInt, kDouble, kString, kArray, kObject };

  JsonVal() : type_(kNull) {}
  static JsonVal null() { return JsonVal(); }
  static JsonVal boolean(bool b) {
    JsonVal v;
    v.type_ = kBool;
    v.b_ = b;
    return v;
  }
  static JsonVal integer(int64_t i) {
    JsonVal v;
    v.type_ = kInt;
    v.i_ = i;
    return v;
  }
  static JsonVal number(double d) {
    JsonVal v;
    v.type_ = kDouble;
    v.d_ = std::isfinite(d) ? d : 0.0;
    return v;
  }
  static JsonVal str(std::string s) {
    JsonVal v;
    v.type_ = kString;
    v.s_ = std::move(s);
    return v;
  }
  static JsonVal array() {
    JsonVal v;
    v.type_ = kArray;
    return v;
  }
  static JsonVal object() {
    JsonVal v;
    v.type_ = kObject;
    return v;
  }

  Type type() const { return type_; }
  bool isNull() const { return type_ == kNull; }
  bool isBool() const { return type_ == kBool; }
  bool isNumber() const { return type_ == kInt || type_ == kDouble; }
  bool isString() const { return type_ == kString; }
  bool isArray() const { return type_ == kArray; }
  bool isObject() const { return type_ == kObject; }

  bool asBool(bool def = false) const {
    if (type_ == kBool) return b_;
    if (type_ == kInt) return i_ != 0;
    return def;
  }
  int64_t asInt(int64_t def = 0) const {
    if (type_ == kInt) return i_;
    if (type_ == kDouble) return static_cast<int64_t>(d_);
    if (type_ == kBool) return b_ ? 1 : 0;
    return def;
  }
  double asDouble(double def = 0.0) const {
    if (type_ == kDouble) return d_;
    if (type_ == kInt) return static_cast<double>(i_);
    if (type_ == kBool) return b_ ? 1.0 : 0.0;
    return def;
  }
  const std::string &asString() const { return s_; }
  std::string asString(const std::string &def) const {
    return type_ == kString ? s_ : def;
  }

  void push(JsonVal elem) {
    if (type_ != kArray) type_ = kArray;
    arr_.push_back(std::move(elem));
  }
  const std::vector<JsonVal> &items() const { return arr_; }

  JsonVal &operator[](const std::string &key) {
    if (type_ != kObject) {
      type_ = kObject;
      obj_.clear();
    }
    return obj_[key];
  }

  const JsonVal *find(const std::string &key) const {
    if (type_ != kObject) return nullptr;
    auto it = obj_.find(key);
    return it == obj_.end() ? nullptr : &it->second;
  }

  bool getBool(const std::string &key, bool def) const {
    const JsonVal *v = find(key);
    return v ? v->asBool(def) : def;
  }
  int64_t getInt(const std::string &key, int64_t def) const {
    const JsonVal *v = find(key);
    return v ? v->asInt(def) : def;
  }
  double getDouble(const std::string &key, double def) const {
    const JsonVal *v = find(key);
    return v ? v->asDouble(def) : def;
  }
  std::string getString(const std::string &key, const std::string &def = "") const {
    const JsonVal *v = find(key);
    return (v && v->isString()) ? v->asString() : def;
  }

  std::string dump() const {
    std::string out;
    out.reserve(128);
    writeTo(out);
    return out;
  }

  static bool parse(const std::string &src, JsonVal &out) {
    size_t pos = 0;
    if (!parseValue(src, pos, out, 0)) return false;
    skipWs(src, pos);
    return pos == src.size();
  }

private:
  Type type_;
  bool b_ = false;
  int64_t i_ = 0;
  double d_ = 0.0;
  std::string s_;
  std::vector<JsonVal> arr_;
  std::map<std::string, JsonVal> obj_;

  static void appendEscaped(std::string &out, const std::string &in) {
    out.push_back('"');
    for (unsigned char c : in) {
      switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b";  break;
      case '\f': out += "\\f";  break;
      case '\n': out += "\\n";  break;
      case '\r': out += "\\r";  break;
      case '\t': out += "\\t";  break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", (unsigned)c);
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));
        }
        break;
      }
    }
    out.push_back('"');
  }

  void writeTo(std::string &out) const {
    switch (type_) {
    case kNull:
      out += "null";
      break;
    case kBool:
      out += b_ ? "true" : "false";
      break;
    case kInt: {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(i_));
      out += buf;
      break;
    }
    case kDouble: {
      if (!std::isfinite(d_)) {
        out += "0";
      } else {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.7g", d_);
        out += buf;
      }
      break;
    }
    case kString:
      appendEscaped(out, s_);
      break;
    case kArray:
      out.push_back('[');
      for (size_t i = 0; i < arr_.size(); ++i) {
        if (i) out.push_back(',');
        arr_[i].writeTo(out);
      }
      out.push_back(']');
      break;
    case kObject: {
      out.push_back('{');
      bool first = true;
      for (const auto &kv : obj_) {
        if (!first) out.push_back(',');
        first = false;
        appendEscaped(out, kv.first);
        out.push_back(':');
        kv.second.writeTo(out);
      }
      out.push_back('}');
      break;
    }
    }
  }

  static void skipWs(const std::string &s, size_t &p) {
    while (p < s.size() && std::isspace(static_cast<unsigned char>(s[p]))) ++p;
  }

  static bool parseString(const std::string &s, size_t &p, std::string &out) {
    if (p >= s.size() || s[p] != '"') return false;
    ++p;
    out.clear();
    while (p < s.size()) {
      char c = s[p++];
      if (c == '"') return true;
      if (static_cast<unsigned char>(c) < 0x20) return false;
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (p >= s.size()) return false;
      char e = s[p++];
      switch (e) {
      case '"':  out.push_back('"');  break;
      case '\\': out.push_back('\\'); break;
      case '/':  out.push_back('/');  break;
      case 'b':  out.push_back('\b'); break;
      case 'f':  out.push_back('\f'); break;
      case 'n':  out.push_back('\n'); break;
      case 'r':  out.push_back('\r'); break;
      case 't':  out.push_back('\t'); break;
      case 'u': {
        if (p + 4 > s.size()) return false;
        unsigned cp = 0;
        for (int i = 0; i < 4; ++i) {
          char h = s[p++];
          cp <<= 4;
          if (h >= '0' && h <= '9') cp |= static_cast<unsigned>(h - '0');
          else if (h >= 'a' && h <= 'f') cp |= static_cast<unsigned>(h - 'a' + 10);
          else if (h >= 'A' && h <= 'F') cp |= static_cast<unsigned>(h - 'A' + 10);
          else return false;
        }
        if (cp < 0x80) {
          out.push_back(static_cast<char>(cp));
        } else if (cp < 0x800) {
          out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
          out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else {
          out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
          out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
          out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        }
        break;
      }
      default:
        return false;
      }
    }
    return false;
  }

  static bool parseValue(const std::string &s, size_t &p, JsonVal &out, int depth) {
    if (depth > 32) return false;
    skipWs(s, p);
    if (p >= s.size()) return false;
    char c = s[p];
    if (c == '{') {
      ++p;
      out = JsonVal::object();
      skipWs(s, p);
      if (p < s.size() && s[p] == '}') {
        ++p;
        return true;
      }
      while (p < s.size()) {
        skipWs(s, p);
        std::string key;
        if (!parseString(s, p, key)) return false;
        skipWs(s, p);
        if (p >= s.size() || s[p] != ':') return false;
        ++p;
        JsonVal val;
        if (!parseValue(s, p, val, depth + 1)) return false;
        out.obj_[std::move(key)] = std::move(val);
        skipWs(s, p);
        if (p >= s.size()) return false;
        if (s[p] == '}') { ++p; return true; }
        if (s[p] != ',') return false;
        ++p;
      }
      return false;
    }
    if (c == '[') {
      ++p;
      out = JsonVal::array();
      skipWs(s, p);
      if (p < s.size() && s[p] == ']') {
        ++p;
        return true;
      }
      while (p < s.size()) {
        JsonVal elem;
        if (!parseValue(s, p, elem, depth + 1)) return false;
        out.arr_.push_back(std::move(elem));
        skipWs(s, p);
        if (p >= s.size()) return false;
        if (s[p] == ']') { ++p; return true; }
        if (s[p] != ',') return false;
        ++p;
      }
      return false;
    }
    if (c == '"') {
      std::string str_val;
      if (!parseString(s, p, str_val)) return false;
      out = JsonVal::str(std::move(str_val));
      return true;
    }
    if (s.compare(p, 4, "true") == 0) {
      p += 4;
      out = JsonVal::boolean(true);
      return true;
    }
    if (s.compare(p, 5, "false") == 0) {
      p += 5;
      out = JsonVal::boolean(false);
      return true;
    }
    if (s.compare(p, 4, "null") == 0) {
      p += 4;
      out = JsonVal::null();
      return true;
    }
    if (c == '-' || (c >= '0' && c <= '9')) {
      const char *start = s.c_str() + p;
      char *end = nullptr;
      bool is_float = false;
      for (size_t q = p; q < s.size(); ++q) {
        char nc = s[q];
        if (nc == '.' || nc == 'e' || nc == 'E') { is_float = true; break; }
        if (nc != '-' && nc != '+' && !(nc >= '0' && nc <= '9')) break;
      }
      if (!is_float) {
        long long iv = std::strtoll(start, &end, 10);
        if (end == start) return false;
        p = static_cast<size_t>(end - s.c_str());
        out = JsonVal::integer(static_cast<int64_t>(iv));
        return true;
      }
      double dv = std::strtod(start, &end);
      if (end == start) return false;
      p = static_cast<size_t>(end - s.c_str());
      out = JsonVal::number(dv);
      return true;
    }
    return false;
  }
};

/* ── Shared SLAM config fields exposed to ROS + Web UI ────────────────────────
 * Excludes ESP32 PCA9685 PWM / tick-scaling / gyro-bias hardware parameters
 * and dead legacy struct fields (side_confirm_ticks, corner_front_block_max,
 * initial_mapsize). Note: jsonToConfig() still accepts ESP32 fields safely if
 * an ESP32 config JSON is imported.                                            */
#define ULTRA_ROS_CFG_FIELDS(XF, XU, XB, XI)                                                       \
  XF(car_width_m) XF(car_length_m) XF(wheel_base_m) XF(oneblock_dist_m)                            \
  XF(corner_align_front_mount_m) XF(wall_snap_side_mount_m) XF(corner_detect_m)                    \
  XB(corner_align_enable) XF(corner_align_wall_conv_m) XU(corner_align_settle_ticks)               \
  XB(wall_snap_enable) XF(wall_snap_k) XF(wall_snap_min_m) XF(wall_snap_max_m) XF(wall_snap_gate_m)\
  XF(wall_snap_max_corr_cells) XB(wall_snap_front) XB(wall_snap_hard_mode) XF(wall_snap_hard_k)    \
  XF(wall_snap_hard_max_gate_rad) XF(wall_snap_hard_max_corr_rad)                                  \
  XB(slip_ff_enable) XF(slip_ff_k) XF(slip_ewma_alpha) XU(slip_min_samples)                        \
  XF(slip_max_per_m) XU(slip_skip_after_turn) XF(slip_ff_max_corr_cells) XF(turn_skid_comp_cw_m)   \
  XF(turn_skid_comp_ccw_m) XB(lock_perp_axis) XB(lock_perp_monitor_enable) XF(lock_perp_budget_m)  \
  XF(speed_mps) XF(turn_kp) XF(heading_ki) XF(turn_max_vel) XF(turn_creep_zone) XF(turn_creep_vel) \
  XU(turn_stable_ticks) XU(turn_timeout_ticks) XF(yaw_tolerance) XF(heading_correction_kp)         \
  XF(heading_max_correction) XB(use_proportional_turn) XB(pose_anchored_blocks)                    \
  XF(lattice_phase_clamp_m) XF(realign_yaw_threshold_deg) XF(reaim_yaw_threshold)                  \
  XU(reaim_lookahead_cells) XF(min_safe_dist) XF(min_safe_dist_side) XF(min_safe_dist_front)       \
  XF(corner_front_block_max_m) XF(iterable_dist) XF(iterable_dist_find_space)                      \
  XF(find_space_overshoot_m) XF(reentry_hysteresis) XF(commit_roundoff) XF(commit_wobble_m) XF(overshoot_ignore_ratio) \
  XF(forward_brake_margin_m) XF(step_down_brake_margin_m) XF(reverse_brake_margin_m)               \
  XF(wall_near_dist) XF(turn_front_margin) XF(free_max_side_dist) XF(parallel_extra_margin)        \
  XU(map_size) XU(hybrid_band_cols) XB(explore_unknown_enabled) XB(explore_pose_anchored)          \
  XB(explore_overwrite_walls) XI(explore_turn_penalty) XU(wait_scan_ticks) XU(obstacle_confirm_ticks) \
  XF(pose_gate_enc_safety) XF(nav_inflate_cost) XB(nav_inflate_no_diag) XF(turn_penalty)           \
  XU(noise_tolerance_blocks)

inline JsonVal configToJson(const ultra_config_t &c) {
  JsonVal o = JsonVal::object();
#define XF(n) o[#n] = JsonVal::number(static_cast<double>(c.n));
#define XU(n) o[#n] = JsonVal::integer(static_cast<int64_t>(c.n));
#define XB(n) o[#n] = JsonVal::boolean(c.n);
#define XI(n) o[#n] = JsonVal::integer(static_cast<int64_t>(c.n));
  ULTRA_ROS_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI
  return o;
}

inline void normalizeConfigUnits(ultra_config_t &c) {
  constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
  if (c.turn_creep_zone > 3.14159f) c.turn_creep_zone *= kDegToRad;
  if (c.yaw_tolerance > 0.5f) c.yaw_tolerance *= kDegToRad;
  if (c.turn_creep_vel > c.turn_max_vel * 0.5f) c.turn_creep_vel = c.turn_max_vel * 0.5f;
}

inline void jsonToConfig(const JsonVal &o, ultra_config_t &c) {
  if (!o.isObject()) return;
#define XF(n) if (const JsonVal *v = o.find(#n); v && v->isNumber()) c.n = static_cast<float>(v->asDouble());
#define XU(n) if (const JsonVal *v = o.find(#n); v && v->isNumber()) c.n = static_cast<decltype(c.n)>(v->asInt());
#define XB(n) if (const JsonVal *v = o.find(#n); v && (v->isBool() || v->isNumber())) c.n = v->asBool();
#define XI(n) if (const JsonVal *v = o.find(#n); v && v->isNumber()) c.n = static_cast<decltype(c.n)>(v->asInt());
  ULTRA_ROS_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI
  normalizeConfigUnits(c);
}

inline JsonVal configExportJson(const ultra_config_t &c) {
  JsonVal root = JsonVal::object();
  root["config"] = configToJson(c);
  std::ostringstream ci;
  ci << "ultra_config_t cfg = {\n";
#define XF(n) ci << "    ." << #n << " = " << static_cast<double>(c.n) << "f,\n";
#define XU(n) ci << "    ." << #n << " = " << static_cast<unsigned long>(c.n) << ",\n";
#define XB(n) ci << "    ." << #n << " = " << (c.n ? "true" : "false") << ",\n";
#define XI(n) ci << "    ." << #n << " = " << static_cast<long>(c.n) << ",\n";
  ULTRA_ROS_CFG_FIELDS(XF, XU, XB, XI)
#undef XF
#undef XU
#undef XB
#undef XI
  ci << "};\n";
  root["c_initializer"] = JsonVal::str(ci.str());
  return root;
}

struct StatusTelemetry {
  double ts_sec = 0.0;
  std::string controller_id;
  bool mapping = false;
  bool calib_active = false;
  bool paused = false;
  float us[US_COUNT] = {10.0f, 10.0f, 10.0f, 10.0f, 10.0f};
  float yaw_rad = 0.0f;
  double odom_m = 0.0;
  float cmd_lin = 0.0f;
  float cmd_ang = 0.0f;
  bool nav_coverage = false;
  bool nav_hybrid = false;
  bool nav_have_target = false;
  int32_t nav_target_x = 0;
  int32_t nav_target_y = 0;
  std::vector<std::pair<int32_t, int32_t>> nav_path;
};

inline JsonVal buildStatusJson(const ultra_status_t &st,
                               const ultra_config_t &c,
                               const StatusTelemetry &tel,
                               const char *state_name) {
  constexpr float kRadToDeg = 57.2957795f;
  JsonVal doc = JsonVal::object();
  doc["type"] = JsonVal::str("status");
  doc["ts"] = JsonVal::number(tel.ts_sec);
  doc["controller_id"] =
      tel.controller_id.empty() ? JsonVal::null() : JsonVal::str(tel.controller_id);

  const char *mode_str = "idle";
  if (st.mode == ULTRA_MODE_NAV) mode_str = "nav";
  else if (st.mode == ULTRA_MODE_MAP_HYBRID) mode_str = "map_hybrid";
  else if (tel.mapping || st.mode == ULTRA_MODE_MAP_OFFLINE) mode_str = "map_offline";

  doc["mode"] = JsonVal::str(mode_str);
  doc["state"] = JsonVal::str(tel.calib_active ? "calib" : (state_name ? state_name : "UNKNOWN"));
  doc["estopped"] = JsonVal::boolean(st.estopped);
  doc["paused"] = JsonVal::boolean(tel.paused);

  JsonVal pose = JsonVal::object();
  pose["cell_x"] = JsonVal::integer(st.cell_x);
  pose["cell_y"] = JsonVal::integer(st.cell_y);
  pose["heading_rad"] = JsonVal::number(tel.yaw_rad);
  pose["heading_deg"] = JsonVal::number(tel.yaw_rad * kRadToDeg);
  doc["pose"] = std::move(pose);

  JsonVal t = JsonVal::object();
  JsonVal us = JsonVal::object();
  us["front"] = JsonVal::number(tel.us[US_FRONT]);
  us["front_left"] = JsonVal::number(tel.us[US_FRONT_LEFT]);
  us["front_right"] = JsonVal::number(tel.us[US_FRONT_RIGHT]);
  us["left"] = JsonVal::number(tel.us[US_LEFT]);
  us["right"] = JsonVal::number(tel.us[US_RIGHT]);
  t["us"] = std::move(us);
  t["yaw_rad"] = JsonVal::number(tel.yaw_rad);
  t["yaw_deg"] = JsonVal::number(tel.yaw_rad * kRadToDeg);
  t["odom_m"] = JsonVal::number(tel.odom_m);

  JsonVal margins = JsonVal::object();
  margins["min_safe_front"] = JsonVal::number(c.min_safe_dist_front);
  margins["min_safe_side"] = JsonVal::number(c.min_safe_dist_side);
  margins["brake"] = JsonVal::number(c.forward_brake_margin_m);
  margins["step_down_brake"] = JsonVal::number(c.step_down_brake_margin_m);
  margins["rev_brake"] = JsonVal::number(c.reverse_brake_margin_m);
  t["margins"] = std::move(margins);

  JsonVal enc = JsonVal::object();
  enc["left"] = JsonVal::integer(0);
  enc["right"] = JsonVal::integer(0);
  t["enc_ticks"] = std::move(enc);

  JsonVal cmd = JsonVal::object();
  cmd["lin"] = JsonVal::number(tel.cmd_lin);
  cmd["ang"] = JsonVal::number(tel.cmd_ang);
  t["cmd"] = std::move(cmd);
  doc["telemetry"] = std::move(t);

  JsonVal mp = JsonVal::object();
  mp["w"] = JsonVal::integer(st.map_w);
  mp["h"] = JsonVal::integer(st.map_h);
  mp["blocks_mapped"] = JsonVal::integer(st.blocks_mapped);
  mp["full"] = JsonVal::boolean(false);
  doc["map"] = std::move(mp);

  JsonVal links = JsonVal::object();
  links["free_heap"] = JsonVal::integer(0);
  links["wifi_dbm"] = JsonVal::integer(0);
  doc["links"] = std::move(links);

  if (st.mode == ULTRA_MODE_NAV) {
    JsonVal nav = JsonVal::object();
    nav["active"] = JsonVal::boolean(st.nav_active);
    nav["hybrid"] = JsonVal::boolean(tel.nav_hybrid);
    nav["coverage"] = JsonVal::boolean(tel.nav_coverage);
    nav["path_len"] = JsonVal::integer(st.nav_path_len);
    nav["arrived"] = JsonVal::boolean(st.nav_arrived);
    nav["replanning"] = JsonVal::boolean(st.nav_replanning);
    if (tel.nav_have_target) {
      JsonVal tgt = JsonVal::object();
      tgt["x"] = JsonVal::integer(tel.nav_target_x);
      tgt["y"] = JsonVal::integer(tel.nav_target_y);
      nav["target"] = std::move(tgt);
    } else {
      nav["target"] = JsonVal::null();
    }
    JsonVal parr = JsonVal::array();
    for (const auto &pt : tel.nav_path) {
      JsonVal pair = JsonVal::array();
      pair.push(JsonVal::integer(pt.first));
      pair.push(JsonVal::integer(pt.second));
      parr.push(std::move(pair));
    }
    nav["path"] = std::move(parr);
    doc["nav"] = std::move(nav);
  }
  return doc;
}

inline JsonVal buildAckJson(const char *ref, bool ok, const char *msg = "") {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("ack");
  d["ref"] = JsonVal::str(ref ? ref : "");
  d["ok"] = JsonVal::boolean(ok);
  d["msg"] = JsonVal::str(msg ? msg : "");
  return d;
}

inline JsonVal buildLogJson(double ts_sec, const char *level, const char *tag, const char *msg) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("log");
  d["ts"] = JsonVal::number(ts_sec);
  d["level"] = JsonVal::str(level ? level : "info");
  d["tag"] = JsonVal::str(tag ? tag : "ROS");
  d["msg"] = JsonVal::str(msg ? msg : "");
  return d;
}

inline JsonVal buildEventJson(const char *kind) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("event");
  d["kind"] = JsonVal::str(kind ? kind : "");
  return d;
}

inline JsonVal buildMapMetaJson(float oneblock_m, uint16_t band_cols) {
  JsonVal m = JsonVal::object();
  m["type"] = JsonVal::str("map_meta");
  m["mode"] = JsonVal::str("hybrid");
  m["cell_size_m"] = JsonVal::number(oneblock_m);
  m["band_cols"] = JsonVal::integer(band_cols);
  return m;
}

inline JsonVal buildMapChunkJson(uint32_t seq, int32_t gx, int32_t gy, bool horiz,
                                 int32_t n, const uint8_t *vals) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("map_chunk");
  d["seq"] = JsonVal::integer(seq);
  d["gx"] = JsonVal::integer(gx);
  d["gy"] = JsonVal::integer(gy);
  d["horiz"] = JsonVal::boolean(horiz);
  d["n"] = JsonVal::integer(n);
  JsonVal a = JsonVal::array();
  if (vals) {
    for (int32_t i = 0; i < n; ++i) a.push(JsonVal::integer(vals[i]));
  }
  d["cells"] = std::move(a);
  return d;
}

inline JsonVal buildRegionRequestJson(uint32_t seq, int32_t gx, int32_t gy, bool horiz, int32_t n) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("region_request");
  d["seq"] = JsonVal::integer(seq);
  d["gx"] = JsonVal::integer(gx);
  d["gy"] = JsonVal::integer(gy);
  d["horiz"] = JsonVal::boolean(horiz);
  d["n"] = JsonVal::integer(n);
  return d;
}

inline JsonVal buildExplorePlanRequestJson(uint32_t seq, int32_t gx, int32_t gy,
                                           int32_t start_dir, float front_m) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("explore_plan_request");
  d["seq"] = JsonVal::integer(seq);
  d["gx"] = JsonVal::integer(gx);
  d["gy"] = JsonVal::integer(gy);
  d["start_dir"] = JsonVal::integer(start_dir);
  d["front_m"] = JsonVal::number(front_m);
  return d;
}

inline JsonVal buildNavWindowRequestJson(uint32_t seq, int32_t cx, int32_t cy, int32_t r) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("nav_window_request");
  d["seq"] = JsonVal::integer(seq);
  d["cx"] = JsonVal::integer(cx);
  d["cy"] = JsonVal::integer(cy);
  d["r"] = JsonVal::integer(r);
  return d;
}

inline JsonVal buildNavPlanRequestJson(uint32_t seq, int32_t mode, int32_t cx, int32_t cy,
                                       int32_t tx, int32_t ty) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("nav_plan_request");
  d["seq"] = JsonVal::integer(seq);
  d["mode"] = JsonVal::integer(mode);
  d["cx"] = JsonVal::integer(cx);
  d["cy"] = JsonVal::integer(cy);
  d["tx"] = JsonVal::integer(tx);
  d["ty"] = JsonVal::integer(ty);
  return d;
}

inline JsonVal buildNavCellUpdateJson(int32_t x, int32_t y, uint8_t val) {
  JsonVal d = JsonVal::object();
  d["type"] = JsonVal::str("nav_cell_update");
  d["x"] = JsonVal::integer(x);
  d["y"] = JsonVal::integer(y);
  d["val"] = JsonVal::integer(val);
  return d;
}

}  // namespace ultra_ros

#endif  // ULTRA_MAP_SIM_ROS_JSON_HPP

#ifndef ULTRA_MAP_SIM_ROS_WS_CODEC_HPP
#define ULTRA_MAP_SIM_ROS_WS_CODEC_HPP

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace ultra_ros {

/* ── RFC 3174 SHA-1 + Base64 for RFC 6455 WebSocket handshake ────────────────── */

inline std::array<uint8_t, 20> sha1Digest(const uint8_t *data, size_t len) {
  auto rotl = [](uint32_t x, int n) -> uint32_t { return (x << n) | (x >> (32 - n)); };
  uint32_t h[5] = {0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u};

  std::vector<uint8_t> msg(data, data + len);
  msg.push_back(0x80u);
  while ((msg.size() % 64) != 56) msg.push_back(0x00u);
  const uint64_t bit_len = static_cast<uint64_t>(len) * 8ULL;
  for (int i = 7; i >= 0; --i) msg.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFFu));

  for (size_t chunk = 0; chunk < msg.size(); chunk += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<uint32_t>(msg[chunk + i * 4]) << 24) |
             (static_cast<uint32_t>(msg[chunk + i * 4 + 1]) << 16) |
             (static_cast<uint32_t>(msg[chunk + i * 4 + 2]) << 8) |
             static_cast<uint32_t>(msg[chunk + i * 4 + 3]);
    }
    for (int i = 16; i < 80; ++i) {
      w[i] = rotl(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; ++i) {
      uint32_t f = 0, k = 0;
      if (i < 20)      { f = (b & c) | ((~b) & d); k = 0x5A827999u; }
      else if (i < 40) { f = b ^ c ^ d;            k = 0x6ED9EBA1u; }
      else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDCu; }
      else             { f = b ^ c ^ d;            k = 0xCA62C1D6u; }
      const uint32_t tmp = rotl(a, 5) + f + e + k + w[i];
      e = d; d = c; c = rotl(b, 30); b = a; a = tmp;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
  }

  std::array<uint8_t, 20> out{};
  for (int i = 0; i < 5; ++i) {
    out[i * 4 + 0] = static_cast<uint8_t>((h[i] >> 24) & 0xFFu);
    out[i * 4 + 1] = static_cast<uint8_t>((h[i] >> 16) & 0xFFu);
    out[i * 4 + 2] = static_cast<uint8_t>((h[i] >> 8) & 0xFFu);
    out[i * 4 + 3] = static_cast<uint8_t>(h[i] & 0xFFu);
  }
  return out;
}

inline std::string base64Encode(const uint8_t *data, size_t len) {
  static constexpr char kTbl[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(((len + 2) / 3) * 4);
  for (size_t i = 0; i < len; i += 3) {
    const uint32_t a = data[i];
    const uint32_t b = (i + 1 < len) ? data[i + 1] : 0u;
    const uint32_t c = (i + 2 < len) ? data[i + 2] : 0u;
    const uint32_t triple = (a << 16) | (b << 8) | c;
    out.push_back(kTbl[(triple >> 18) & 0x3Fu]);
    out.push_back(kTbl[(triple >> 12) & 0x3Fu]);
    out.push_back((i + 1 < len) ? kTbl[(triple >> 6) & 0x3Fu] : '=');
    out.push_back((i + 2 < len) ? kTbl[triple & 0x3Fu] : '=');
  }
  return out;
}

inline std::string computeWsAcceptKey(const std::string &client_key) {
  static constexpr const char *kMagic = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
  std::string trimmed = client_key;
  while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.front()))) {
    trimmed.erase(trimmed.begin());
  }
  while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.back()))) {
    trimmed.pop_back();
  }
  const std::string combined = trimmed + kMagic;
  const auto digest = sha1Digest(reinterpret_cast<const uint8_t *>(combined.data()), combined.size());
  return base64Encode(digest.data(), digest.size());
}

/* ── HTTP/1.x request parser ─────────────────────────────────────────────────── */

struct HttpRequest {
  std::string method;
  std::string path;  // Query stripped
  std::map<std::string, std::string> headers;  // Lowercase keys
  std::string body;

  std::string header(const std::string &lower_key) const {
    auto it = headers.find(lower_key);
    return it == headers.end() ? std::string() : it->second;
  }
  bool isWsUpgrade() const {
    std::string up = header("upgrade");
    for (char &ch : up) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return up == "websocket" && !header("sec-websocket-key").empty();
  }
};

enum class ParseStatus { kNeedMore, kOk, kError };

inline ParseStatus tryParseHttpRequest(std::string &rx_buf, HttpRequest &out,
                                       size_t max_body_bytes = 2 * 1024 * 1024) {
  const size_t hdr_end = rx_buf.find("\r\n\r\n");
  if (hdr_end == std::string::npos) {
    if (rx_buf.size() > 32768) return ParseStatus::kError;
    return ParseStatus::kNeedMore;
  }

  const size_t first_line_end = rx_buf.find("\r\n");
  const std::string req_line = rx_buf.substr(0, first_line_end);
  const size_t sp1 = req_line.find(' ');
  const size_t sp2 = (sp1 == std::string::npos) ? std::string::npos : req_line.find(' ', sp1 + 1);
  if (sp1 == std::string::npos || sp2 == std::string::npos) return ParseStatus::kError;

  HttpRequest req;
  req.method = req_line.substr(0, sp1);
  std::string target = req_line.substr(sp1 + 1, sp2 - sp1 - 1);
  const size_t qpos = target.find('?');
  req.path = (qpos == std::string::npos) ? target : target.substr(0, qpos);

  size_t pos = first_line_end + 2;
  size_t content_len = 0;
  while (pos < hdr_end) {
    size_t line_end = rx_buf.find("\r\n", pos);
    if (line_end == std::string::npos || line_end > hdr_end) line_end = hdr_end;
    const size_t colon = rx_buf.find(':', pos);
    if (colon != std::string::npos && colon < line_end) {
      std::string k = rx_buf.substr(pos, colon - pos);
      for (char &ch : k) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
      size_t vs = colon + 1;
      while (vs < line_end && (rx_buf[vs] == ' ' || rx_buf[vs] == '\t')) ++vs;
      std::string v = rx_buf.substr(vs, line_end - vs);
      while (!v.empty() && (v.back() == ' ' || v.back() == '\t')) v.pop_back();
      if (k == "content-length") {
        unsigned long long parsed = std::strtoull(v.c_str(), nullptr, 10);
        if (parsed > max_body_bytes) return ParseStatus::kError;
        content_len = static_cast<size_t>(parsed);
      }
      req.headers[std::move(k)] = std::move(v);
    }
    pos = line_end + 2;
  }

  const size_t total_len = hdr_end + 4 + content_len;
  if (rx_buf.size() < total_len) return ParseStatus::kNeedMore;

  req.body = rx_buf.substr(hdr_end + 4, content_len);
  rx_buf.erase(0, total_len);
  out = std::move(req);
  return ParseStatus::kOk;
}

/* ── RFC 6455 WebSocket frame decoder / encoder ──────────────────────────────── */

struct WsFrame {
  bool fin = true;
  uint8_t opcode = 0;
  std::string payload;
};

inline ParseStatus tryDecodeWsFrame(std::string &rx_buf, WsFrame &out,
                                    size_t max_payload_bytes = 512 * 1024) {
  if (rx_buf.size() < 2) return ParseStatus::kNeedMore;
  const uint8_t b0 = static_cast<uint8_t>(rx_buf[0]);
  const uint8_t b1 = static_cast<uint8_t>(rx_buf[1]);
  const bool fin = (b0 & 0x80u) != 0;
  const uint8_t opcode = b0 & 0x0Fu;
  const bool masked = (b1 & 0x80u) != 0;
  uint64_t len = b1 & 0x7Fu;
  size_t off = 2;

  if (len == 126) {
    if (rx_buf.size() < off + 2) return ParseStatus::kNeedMore;
    len = (static_cast<uint64_t>(static_cast<uint8_t>(rx_buf[off])) << 8) |
          static_cast<uint64_t>(static_cast<uint8_t>(rx_buf[off + 1]));
    off += 2;
  } else if (len == 127) {
    if (rx_buf.size() < off + 8) return ParseStatus::kNeedMore;
    len = 0;
    for (int i = 0; i < 8; ++i) {
      len = (len << 8) | static_cast<uint64_t>(static_cast<uint8_t>(rx_buf[off + i]));
    }
    off += 8;
  }

  if (len > max_payload_bytes) return ParseStatus::kError;
  const size_t mask_len = masked ? 4u : 0u;
  const size_t total = off + mask_len + static_cast<size_t>(len);
  if (rx_buf.size() < total) return ParseStatus::kNeedMore;

  out.fin = fin;
  out.opcode = opcode;
  out.payload.resize(static_cast<size_t>(len));
  const uint8_t *mask = masked ? reinterpret_cast<const uint8_t *>(&rx_buf[off]) : nullptr;
  const size_t data_off = off + mask_len;
  for (size_t i = 0; i < static_cast<size_t>(len); ++i) {
    const uint8_t raw = static_cast<uint8_t>(rx_buf[data_off + i]);
    out.payload[i] = static_cast<char>(mask ? (raw ^ mask[i & 3]) : raw);
  }
  rx_buf.erase(0, total);
  return ParseStatus::kOk;
}

inline std::string encodeWsFrame(uint8_t opcode, const std::string &payload) {
  std::string out;
  const size_t n = payload.size();
  out.reserve(n + 10);
  out.push_back(static_cast<char>(0x80u | (opcode & 0x0Fu)));
  if (n < 126) {
    out.push_back(static_cast<char>(n));
  } else if (n <= 0xFFFFu) {
    out.push_back(static_cast<char>(126));
    out.push_back(static_cast<char>((n >> 8) & 0xFFu));
    out.push_back(static_cast<char>(n & 0xFFu));
  } else {
    out.push_back(static_cast<char>(127));
    for (int i = 7; i >= 0; --i) {
      out.push_back(static_cast<char>((static_cast<uint64_t>(n) >> (i * 8)) & 0xFFu));
    }
  }
  out.append(payload);
  return out;
}

inline std::string makeHttpResponse(int status_code, const char *status_text,
                                    const char *content_type, const std::string &body,
                                    const char *extra_headers = nullptr) {
  std::string out = "HTTP/1.1 " + std::to_string(status_code) + " " + status_text + "\r\n";
  out += "Content-Type: " + std::string(content_type) + "\r\n";
  out += "Content-Length: " + std::to_string(body.size()) + "\r\n";
  out += "Cache-Control: no-cache, no-store, must-revalidate\r\n";
  out += "Connection: close\r\n";
  if (extra_headers && *extra_headers) out += extra_headers;
  out += "\r\n";
  out += body;
  return out;
}

inline std::string makeWsHandshakeResponse(const std::string &client_key) {
  const std::string accept = computeWsAcceptKey(client_key);
  std::string out = "HTTP/1.1 101 Switching Protocols\r\n";
  out += "Upgrade: websocket\r\n";
  out += "Connection: Upgrade\r\n";
  out += "Sec-WebSocket-Accept: " + accept + "\r\n\r\n";
  return out;
}

}  // namespace ultra_ros

#endif  // ULTRA_MAP_SIM_ROS_WS_CODEC_HPP

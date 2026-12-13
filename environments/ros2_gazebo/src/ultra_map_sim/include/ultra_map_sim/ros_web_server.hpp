#ifndef ULTRA_MAP_SIM_ROS_WEB_SERVER_HPP
#define ULTRA_MAP_SIM_ROS_WEB_SERVER_HPP

#include <atomic>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "ultra_map_sim/ros_ws_codec.hpp"

namespace ultra_ros {

struct HttpResult {
  int status = 200;
  std::string content_type = "application/json";
  std::string body;
};

using HttpHandler = std::function<HttpResult(const HttpRequest &)>;
using WsMessageHandler = std::function<void(int client_id, const std::string &payload)>;
using WsConnectHandler = std::function<void(int client_id)>;
using WsDisconnectHandler = std::function<void(int client_id)>;

#if !defined(_WIN32)

/* Lightweight single-thread poll() HTTP + RFC 6455 WebSocket server for ROS. */
class RosWebServer {
public:
  RosWebServer() = default;
  ~RosWebServer() { stop(); }

  RosWebServer(const RosWebServer &) = delete;
  RosWebServer &operator=(const RosWebServer &) = delete;

  void setHttpHandler(HttpHandler fn) { http_handler_ = std::move(fn); }
  void setWsHandlers(WsConnectHandler on_conn,
                     WsMessageHandler on_msg,
                     WsDisconnectHandler on_disc) {
    ws_on_connect_ = std::move(on_conn);
    ws_on_message_ = std::move(on_msg);
    ws_on_disconnect_ = std::move(on_disc);
  }

  bool start(uint16_t port, std::string web_root) {
    if (running_.load()) return true;
    web_root_ = std::move(web_root);

    if (::pipe(wake_pipe_) != 0) return false;
    setNonBlock(wake_pipe_[0]);
    setNonBlock(wake_pipe_[1]);

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
      closePipe();
      return false;
    }

    int opt = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    setNonBlock(listen_fd_);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);
    if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 ||
        ::listen(listen_fd_, 16) != 0) {
      ::close(listen_fd_);
      listen_fd_ = -1;
      closePipe();
      return false;
    }

    stop_ = false;
    running_ = true;
    io_thread_ = std::thread(&RosWebServer::runLoop, this);
    return true;
  }

  void stop() {
    if (!running_.load()) return;
    stop_ = true;
    wakePoll();
    if (io_thread_.joinable()) io_thread_.join();
    if (listen_fd_ >= 0) {
      ::close(listen_fd_);
      listen_fd_ = -1;
    }
    closePipe();
    running_ = false;
  }

  int wsClientCount() const { return ws_count_.load(); }

  void sendTo(int client_id, const std::string &text) {
    std::shared_ptr<TxSlot> slot;
    {
      std::lock_guard<std::mutex> lk(slots_mu_);
      auto it = ws_slots_.find(client_id);
      if (it == ws_slots_.end()) return;
      slot = it->second;
    }
    const std::string frame = encodeWsFrame(0x1u, text);
    {
      std::lock_guard<std::mutex> lk(slot->mu);
      if (slot->tx.size() < kMaxClientTxQueueBytes) slot->tx.append(frame);
    }
    wakePoll();
  }

  void broadcast(const std::string &text) {
    std::vector<std::shared_ptr<TxSlot>> targets;
    {
      std::lock_guard<std::mutex> lk(slots_mu_);
      if (ws_slots_.empty()) return;
      targets.reserve(ws_slots_.size());
      for (const auto &kv : ws_slots_) targets.push_back(kv.second);
    }
    const std::string frame = encodeWsFrame(0x1u, text);
    for (const auto &slot : targets) {
      std::lock_guard<std::mutex> lk(slot->mu);
      if (slot->tx.size() < kMaxClientTxQueueBytes) slot->tx.append(frame);
    }
    wakePoll();
  }

private:
  static constexpr size_t kMaxClientTxQueueBytes = 4 * 1024 * 1024;

  struct TxSlot {
    std::mutex mu;
    std::string tx;
  };

  struct Client {
    int fd = -1;
    int id = 0;
    bool is_ws = false;
    bool close_after_tx = false;
    bool dead = false;
    std::string rx_buf;
    std::string ws_frag;
    std::shared_ptr<TxSlot> tx = std::make_shared<TxSlot>();
  };

  std::string web_root_;
  int listen_fd_ = -1;
  int wake_pipe_[2] = {-1, -1};
  std::atomic<bool> stop_{false};
  std::atomic<bool> running_{false};
  std::atomic<int> ws_count_{0};
  int next_client_id_ = 1;
  std::thread io_thread_;

  std::mutex slots_mu_;
  std::map<int, std::shared_ptr<TxSlot>> ws_slots_;
  std::vector<Client> clients_;

  HttpHandler http_handler_;
  WsConnectHandler ws_on_connect_;
  WsMessageHandler ws_on_message_;
  WsDisconnectHandler ws_on_disconnect_;

  static void setNonBlock(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags >= 0) ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  }

  void closePipe() {
    if (wake_pipe_[0] >= 0) { ::close(wake_pipe_[0]); wake_pipe_[0] = -1; }
    if (wake_pipe_[1] >= 0) { ::close(wake_pipe_[1]); wake_pipe_[1] = -1; }
  }

  void wakePoll() {
    if (wake_pipe_[1] >= 0) {
      const char b = 1;
      if (::write(wake_pipe_[1], &b, 1) < 0) {}
    }
  }

  void queueClientRaw(Client &c, const std::string &bytes) {
    std::lock_guard<std::mutex> lk(c.tx->mu);
    c.tx->tx.append(bytes);
  }

  static const char *statusReason(int code) {
    switch (code) {
    case 200: return "OK";
    case 400: return "Bad Request";
    case 404: return "Not Found";
    case 405: return "Method Not Allowed";
    case 500: return "Internal Server Error";
    default:  return "OK";
    }
  }

  static const char *mimeFromPath(const std::string &path) {
    auto endsWith = [&](const char *sfx) {
      const size_t n = std::strlen(sfx);
      return path.size() >= n && path.compare(path.size() - n, n, sfx) == 0;
    };
    if (endsWith(".html")) return "text/html; charset=utf-8";
    if (endsWith(".js"))   return "application/javascript; charset=utf-8";
    if (endsWith(".css"))  return "text/css; charset=utf-8";
    if (endsWith(".json")) return "application/json";
    if (endsWith(".svg"))  return "image/svg+xml";
    if (endsWith(".png"))  return "image/png";
    if (endsWith(".txt"))  return "text/plain; charset=utf-8";
    return "application/octet-stream";
  }

  bool tryServeStatic(const std::string &path, HttpResult &res) const {
    if (web_root_.empty()) return false;
    std::string rel = (path == "/" || path.empty()) ? "/index.html" : path;
    if (rel.find("..") != std::string::npos || rel.find('\\') != std::string::npos ||
        rel.find('\0') != std::string::npos) {
      return false;
    }
    const std::string full = web_root_ + rel;
    std::ifstream ifs(full, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) return false;
    const std::streamsize sz = ifs.tellg();
    if (sz < 0) return false;
    ifs.seekg(0, std::ios::beg);
    res.body.resize(static_cast<size_t>(sz));
    if (sz > 0) ifs.read(&res.body[0], sz);
    res.status = 200;
    res.content_type = mimeFromPath(rel);
    return true;
  }

  void handleHttpRequest(Client &c, const HttpRequest &req) {
    if (req.isWsUpgrade()) {
      const std::string hs = makeWsHandshakeResponse(req.header("sec-websocket-key"));
      queueClientRaw(c, hs);
      c.is_ws = true;
      {
        std::lock_guard<std::mutex> lk(slots_mu_);
        ws_slots_[c.id] = c.tx;
        ws_count_.store(static_cast<int>(ws_slots_.size()));
      }
      if (ws_on_connect_) ws_on_connect_(c.id);
      return;
    }

    HttpResult res;
    if (http_handler_) {
      res = http_handler_(req);
    } else {
      res.status = 404;
      res.content_type = "text/plain";
      res.body = "Not found";
    }
    if (res.status == 404 && req.method == "GET") {
      HttpResult file_res;
      if (tryServeStatic(req.path, file_res)) res = std::move(file_res);
    }

    queueClientRaw(c, makeHttpResponse(res.status, statusReason(res.status),
                                       res.content_type.c_str(), res.body));
    c.close_after_tx = true;
  }

  void processClientRx(Client &c) {
    while (!c.dead) {
      if (!c.is_ws) {
        HttpRequest req;
        const ParseStatus st = tryParseHttpRequest(c.rx_buf, req);
        if (st == ParseStatus::kNeedMore) break;
        if (st == ParseStatus::kError) {
          c.dead = true;
          break;
        }
        handleHttpRequest(c, req);
      } else {
        WsFrame f;
        const ParseStatus st = tryDecodeWsFrame(c.rx_buf, f);
        if (st == ParseStatus::kNeedMore) break;
        if (st == ParseStatus::kError) {
          c.dead = true;
          break;
        }
        if (f.opcode == 0x8u) {  // Close
          queueClientRaw(c, encodeWsFrame(0x8u, ""));
          c.close_after_tx = true;
          break;
        } else if (f.opcode == 0x9u) {  // Ping
          queueClientRaw(c, encodeWsFrame(0xAu, f.payload));
        } else if (f.opcode == 0x1u || f.opcode == 0x0u) {  // Text / Continuation
          c.ws_frag.append(f.payload);
          if (f.fin) {
            std::string msg = std::move(c.ws_frag);
            c.ws_frag.clear();
            if (ws_on_message_) ws_on_message_(c.id, msg);
          }
        }
      }
    }
  }

  void runLoop() {
    while (!stop_.load()) {
      std::vector<pollfd> pfds;
      pfds.reserve(2 + clients_.size());
      pfds.push_back(pollfd{wake_pipe_[0], POLLIN, 0});
      pfds.push_back(pollfd{listen_fd_, POLLIN, 0});

      for (auto &c : clients_) {
        short ev = POLLIN;
        {
          std::lock_guard<std::mutex> lk(c.tx->mu);
          if (!c.tx->tx.empty()) ev |= POLLOUT;
        }
        pfds.push_back(pollfd{c.fd, ev, 0});
      }

      const int pr = ::poll(pfds.data(), static_cast<nfds_t>(pfds.size()), 100);
      if (pr < 0) {
        if (errno == EINTR) continue;
        break;
      }

      if (pfds[0].revents & POLLIN) {
        char drain[64];
        while (::read(wake_pipe_[0], drain, sizeof(drain)) > 0) {}
      }

      if (pfds[1].revents & POLLIN) {
        while (true) {
          sockaddr_in peer{};
          socklen_t plen = sizeof(peer);
          int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr *>(&peer), &plen);
          if (cfd < 0) break;
          setNonBlock(cfd);
          int nd = 1;
          ::setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nd, sizeof(nd));
          Client c;
          c.fd = cfd;
          c.id = next_client_id_++;
          clients_.push_back(std::move(c));
        }
      }

      for (size_t i = 0; i < clients_.size() && (i + 2) < pfds.size(); ++i) {
        Client &c = clients_[i];
        const short rev = pfds[i + 2].revents;
        if (rev & (POLLERR | POLLHUP | POLLNVAL)) {
          c.dead = true;
          continue;
        }
        if (rev & POLLIN) {
          char buf[4096];
          while (true) {
            const ssize_t n = ::recv(c.fd, buf, sizeof(buf), 0);
            if (n > 0) {
              c.rx_buf.append(buf, static_cast<size_t>(n));
            } else if (n == 0) {
              c.dead = true;
              break;
            } else {
              if (errno == EAGAIN || errno == EWOULDBLOCK) break;
              c.dead = true;
              break;
            }
          }
          if (!c.dead) processClientRx(c);
        }
        if (!c.dead) {
          std::lock_guard<std::mutex> lk(c.tx->mu);
          if (!c.tx->tx.empty()) {
            const ssize_t n = ::send(c.fd, c.tx->tx.data(), c.tx->tx.size(), MSG_NOSIGNAL);
            if (n > 0) {
              c.tx->tx.erase(0, static_cast<size_t>(n));
            } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
              c.dead = true;
            }
          }
          if (c.close_after_tx && c.tx->tx.empty()) c.dead = true;
        }
      }

      for (auto it = clients_.begin(); it != clients_.end();) {
        if (it->dead) {
          if (it->is_ws) {
            {
              std::lock_guard<std::mutex> lk(slots_mu_);
              ws_slots_.erase(it->id);
              ws_count_.store(static_cast<int>(ws_slots_.size()));
            }
            if (ws_on_disconnect_) ws_on_disconnect_(it->id);
          }
          if (it->fd >= 0) ::close(it->fd);
          it = clients_.erase(it);
        } else {
          ++it;
        }
      }
    }

    for (auto &c : clients_) {
      if (c.fd >= 0) ::close(c.fd);
    }
    clients_.clear();
    {
      std::lock_guard<std::mutex> lk(slots_mu_);
      ws_slots_.clear();
      ws_count_.store(0);
    }
  }
};

#endif  // !defined(_WIN32)

}  // namespace ultra_ros

#endif  // ULTRA_MAP_SIM_ROS_WEB_SERVER_HPP

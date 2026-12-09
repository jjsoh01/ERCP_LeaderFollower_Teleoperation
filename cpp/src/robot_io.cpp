// Built-in robot transport: no vendor library, same wire protocol as the Python SDK 2.2.1
// in ../fairino/Robot.py, so it works with any controller firmware that Python works with.
//   commands : XML-RPC over HTTP/1.1 on port 20003 (/RPC2), kept-alive and reopened when
//              the server closes it (Abyss allows 30 requests per connection)
//   state    : binary stream on port 20004 (fr_state.cpp), read by a background thread;
//              when the web UI started this program, the joints are forwarded to it at 25 Hz
#include "robot_io.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fr_state.hpp"
#include "ui_link.hpp"

namespace {

constexpr int RPC_PORT = 20003;
constexpr int ERR_RPC = -4;            // Python SDK: ERR_RPC_ERROR
constexpr int ERR_SAFETY = 99;         // Python SDK: GetSafetyCode() when a safety stop is active
constexpr double STATE_STALE_S = 0.5;  // actual_q() returns NaN when no packet for this long
constexpr double UI_PERIOD_S = 0.04;   // joint updates to the web UI

int tcp_connect(const std::string& ip, int port, double timeout_s) {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) return -1;
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  if (inet_pton(AF_INET, ip.c_str(), &a.sin_addr) != 1) {
    ::close(fd);
    return -1;
  }
  // SO_SNDTIMEO also bounds connect() on Linux
  timeval tv{(time_t)timeout_s, (suseconds_t)((timeout_s - (time_t)timeout_s) * 1e6)};
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
  if (::connect(fd, (sockaddr*)&a, sizeof a) != 0) {
    ::close(fd);
    return -1;
  }
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
  return fd;
}

bool send_all(int fd, const std::string& s) {
  size_t off = 0;
  while (off < s.size()) {
    ssize_t n = ::send(fd, s.data() + off, s.size() - off, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) return false;
    off += (size_t)n;
  }
  return true;
}

// ---- tiny XML-RPC (only ints, doubles and arrays of them) ------------------------------
struct XVal {
  enum Kind { INT, DBL, ARR } kind;
  double num = 0;
  std::vector<double> arr;
};
XVal xi(int v) { return {XVal::INT, (double)v, {}}; }
XVal xd(double v) { return {XVal::DBL, v, {}}; }
XVal xa(std::vector<double> v) { return {XVal::ARR, 0, std::move(v)}; }

void put_value(std::string& o, double v, bool is_int) {
  char b[64];
  if (is_int) snprintf(b, sizeof b, "<value><int>%d</int></value>", (int)v);
  else snprintf(b, sizeof b, "<value><double>%.17g</double></value>", v);
  o += b;
}

std::string build_call(const char* method, const std::vector<XVal>& params) {
  std::string o = "<?xml version='1.0'?>\n<methodCall>\n<methodName>";
  o += method;
  o += "</methodName>\n<params>\n";
  for (auto& p : params) {
    o += "<param>\n";
    if (p.kind == XVal::ARR) {
      o += "<value><array><data>\n";
      for (double v : p.arr) put_value(o, v, false);
      o += "</data></array></value>";
    } else {
      put_value(o, p.num, p.kind == XVal::INT);
    }
    o += "\n</param>\n";
  }
  o += "</params>\n</methodCall>\n";
  return o;
}

// all scalar numbers in the response body, in document order
bool parse_response(const std::string& body, std::vector<double>& out) {
  if (body.find("<fault>") != std::string::npos) return false;
  if (body.find("<methodResponse>") == std::string::npos) return false;
  static const char* tags[] = {"i4", "int", "double", "boolean"};
  size_t pos = 0;
  while (true) {
    size_t best = std::string::npos, tag_len = 0;
    for (const char* t : tags) {
      std::string open = std::string("<") + t + ">";
      size_t p = body.find(open, pos);
      if (p < best) {
        best = p;
        tag_len = open.size();
      }
    }
    if (best == std::string::npos) break;
    size_t s = best + tag_len;
    out.push_back(strtod(body.c_str() + s, nullptr));
    pos = s;
  }
  return true;
}

size_t find_ci(const std::string& hay, const char* needle) {
  std::string h = hay, n = needle;
  for (auto& c : h) c = (char)tolower((unsigned char)c);
  for (auto& c : n) c = (char)tolower((unsigned char)c);
  return h.find(n);
}

}  // namespace

struct Robot::Impl {
  std::string ip;
  // ---- XML-RPC ----
  int rpc_fd = -1;
  std::mutex rpc_mu;
  // ---- state stream ----
  StateStream state;
  double t_ui = 0.0;
  std::string ui_src;

  ~Impl() { shutdown(); }

  // one call; reopens the connection and retries if the server closed it
  bool call(const char* method, const std::vector<XVal>& params, std::vector<double>& out) {
    std::lock_guard<std::mutex> lk(rpc_mu);
    std::string body = build_call(method, params);
    char hdr[256];
    snprintf(hdr, sizeof hdr,
             "POST /RPC2 HTTP/1.1\r\nHost: %s:%d\r\nUser-Agent: fr5-cpp\r\n"
             "Content-Type: text/xml\r\nContent-Length: %zu\r\n\r\n",
             ip.c_str(), RPC_PORT, body.size());
    std::string req = std::string(hdr) + body;
    for (int attempt = 0; attempt < 3; ++attempt) {
      if (rpc_fd < 0) rpc_fd = tcp_connect(ip, RPC_PORT, 1.0);
      if (rpc_fd < 0) continue;
      std::string resp;
      bool close_after = false;
      if (send_all(rpc_fd, req) && read_http(rpc_fd, resp, close_after)) {
        if (close_after) drop_rpc();
        out.clear();
        return parse_response(resp, out);
      }
      drop_rpc();   // stale keep-alive connection: reconnect and resend
    }
    return false;
  }

  void drop_rpc() {
    if (rpc_fd >= 0) ::close(rpc_fd);
    rpc_fd = -1;
  }

  static bool read_http(int fd, std::string& body, bool& close_after) {
    std::string buf;
    char tmp[8192];
    size_t hdr_end = std::string::npos;
    long len = -1;
    while (true) {
      if (hdr_end == std::string::npos) {
        hdr_end = buf.find("\r\n\r\n");
        if (hdr_end != std::string::npos) {
          std::string h = buf.substr(0, hdr_end);
          if (h.compare(0, 5, "HTTP/") != 0) return false;
          size_t p = find_ci(h, "content-length:");
          if (p == std::string::npos) return false;
          len = strtol(h.c_str() + p + 15, nullptr, 10);
          close_after = find_ci(h, "connection: close") != std::string::npos;
        }
      }
      if (hdr_end != std::string::npos && (long)(buf.size() - hdr_end - 4) >= len) {
        body = buf.substr(hdr_end + 4, (size_t)len);
        return true;
      }
      ssize_t n = ::recv(fd, tmp, sizeof tmp, 0);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) return false;
      buf.append(tmp, (size_t)n);
    }
  }

  int call_err(const char* method, const std::vector<XVal>& params = {}) {
    std::vector<double> r;
    if (!call(method, params, r) || r.empty()) return ERR_RPC;
    return (int)r[0];
  }

  bool start_state() {
    if (ui::active())
      state.on_packet([this](const RobotState& st) {
        if (st.t - t_ui < UI_PERIOD_S) return;
        t_ui = st.t;
        char b[300];
        snprintf(b, sizeof b, "{\"type\": \"q\"%s%s%s, \"q\": [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]}",
                 ui_src.empty() ? "" : ", \"src\": \"", ui_src.c_str(), ui_src.empty() ? "" : "\"", st.q[0],
                 st.q[1], st.q[2], st.q[3], st.q[4], st.q[5]);
        ui::send(b);
      });
    return state.start(ip, 1.5);
  }

  void shutdown() {
    state.stop();
    std::lock_guard<std::mutex> lk(rpc_mu);
    drop_rpc();
  }
};

Robot::Robot() : r_(new Impl()) {}

Robot::~Robot() { close(); }

// error codes: -2 state port (20004) unreachable / no packets, -4 XML-RPC (20003) failed
int Robot::connect(const std::string& ip) {
  r_->ip = ip;
  r_->ui_src = ui_src;
  if (!r_->start_state()) {
    r_->shutdown();
    return -2;
  }
  std::vector<double> r;
  if (!r_->call("GetControllerIP", {}, r)) {   // same reachability check as the Python SDK
    r_->shutdown();
    return ERR_RPC;
  }
  open_ = true;
  return 0;
}

int Robot::enable(int on) { return r_->call_err("RobotEnable", {xi(on)}); }
int Robot::mode(int m) { return r_->call_err("Mode", {xi(m)}); }
int Robot::servo_start() { return r_->call_err("ServoMoveStart"); }
int Robot::servo_end() { return r_->call_err("ServoMoveEnd"); }

int Robot::servo_j(const Vec6& q, double cmdT, double filterT, double gain) {
  RobotState st = r_->state.latest();   // Python SDK checks GetSafetyCode() first
  if (st.safety0 == 1 || st.safety1 == 1) return ERR_SAFETY;
  std::vector<double> jp(q.data(), q.data() + 6);
  return r_->call_err("ServoJ", {xa(jp), xa({0.0, 0.0, 0.0, 0.0}), xd(0.0), xd(0.0), xd(cmdT),
                                 xd(filterT), xd(gain), xi(0)});
}

Vec6 Robot::actual_q() {
  Vec6 out;
  RobotState st = r_->state.latest();
  if (st.t < 0 || now() - st.t > STATE_STALE_S) {
    out.setConstant(NAN);
    return out;
  }
  for (int i = 0; i < 6; ++i) out[i] = st.q[i];
  return out;
}

int Robot::soft_limits(double neg[6], double pos[6]) {
  std::vector<double> r;
  if (!r_->call("GetJointSoftLimitDeg", {xi(1)}, r) || r.empty()) return ERR_RPC;
  if (r[0] != 0) return (int)r[0];
  if (r.size() < 13) return ERR_RPC;
  for (int i = 0; i < 6; ++i) {   // [err, j1min, j1max, j2min, j2max, ...]
    neg[i] = r[1 + 2 * i];
    pos[i] = r[2 + 2 * i];
  }
  return 0;
}

void Robot::close() {
  if (!open_) return;
  open_ = false;
  r_->shutdown();
}

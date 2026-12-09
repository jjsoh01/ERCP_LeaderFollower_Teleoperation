#include "fr_state.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

#include "util.hpp"

namespace {
constexpr int STATE_PORT = 20004;
constexpr double SILENT_RECONNECT_S = 2.0;   // no bytes for this long -> drop and reconnect
// RobotStatePkg byte offsets (fairino/Robot.py; checked against a live packet)
constexpr size_t OFF_MAIN_CODE = 7;     // int32
constexpr size_t OFF_SUB_CODE = 11;     // int32
constexpr size_t OFF_ROBOT_MODE = 15;   // uint8
constexpr size_t OFF_JT_CUR_POS = 16;   // double[6]
constexpr size_t OFF_ESTOP = 549;       // uint8
constexpr size_t OFF_SAFETY0 = 564;     // uint8
constexpr size_t OFF_SAFETY1 = 565;     // uint8
constexpr size_t OFF_ENABLE = 771;      // int32

int connect_to(const std::string& ip, int port, double timeout_s) {
  int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) return -1;
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  timeval tv{(time_t)timeout_s, (suseconds_t)((timeout_s - (time_t)timeout_s) * 1e6)};
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);   // also bounds connect()
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  if (inet_pton(AF_INET, ip.c_str(), &a.sin_addr) != 1 || ::connect(fd, (sockaddr*)&a, sizeof a) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

template <class T>
T rd(const uint8_t* p, size_t off, size_t avail) {
  T v{};
  if (off + sizeof(T) <= avail) memcpy(&v, p + off, sizeof(T));
  return v;
}
}  // namespace

bool StateStream::start(const std::string& ip, double wait_s) {
  stop();
  ip_ = ip;
  {
    std::lock_guard<std::mutex> lk(mu_);
    st_ = RobotState{};
  }
  run_ = true;
  th_ = std::thread([this] { loop(); });
  double t0 = now();
  while (now() - t0 < wait_s) {
    if (latest().t > 0) return true;
    sleep_s(0.01);
  }
  return latest().t > 0;
}

void StateStream::stop() {
  run_ = false;
  if (fd_ >= 0) ::shutdown(fd_, SHUT_RDWR);
  if (th_.joinable()) th_.join();
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

RobotState StateStream::latest() {
  std::lock_guard<std::mutex> lk(mu_);
  return st_;
}

void StateStream::loop() {
  std::string buf;
  char tmp[16384];
  double last_rx = 0.0;
  while (run_) {
    if (fd_ < 0) {
      int fd = connect_to(ip_, STATE_PORT, 0.3);
      if (fd < 0) {
        for (int i = 0; i < 20 && run_; ++i) sleep_s(0.025);   // retry every 0.5 s
        continue;
      }
      fd_ = fd;
      buf.clear();
      last_rx = now();
    }
    ssize_t n = ::recv(fd_, tmp, sizeof tmp, 0);
    if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
      // silent socket (controller rebooted: the old TCP session never closes) -> reconnect
      if (now() - last_rx > SILENT_RECONNECT_S) {
        ::close(fd_);
        fd_ = -1;
      }
      continue;
    }
    last_rx = now();
    if (n <= 0) {   // closed / error: reconnect (like the Python SDK)
      ::close(fd_);
      fd_ = -1;
      continue;
    }
    buf.append(tmp, (size_t)n);
    parse(buf);
    if (buf.size() > (1u << 20)) buf.clear();   // never grow without bound
  }
}

void StateStream::parse(std::string& buf) {
  size_t i = 0;
  while (true) {
    while (i + 1 < buf.size() && !((uint8_t)buf[i] == 0x5A && (uint8_t)buf[i + 1] == 0x5A)) ++i;
    if (i + 5 > buf.size()) break;
    const uint8_t* p = (const uint8_t*)buf.data() + i;
    size_t len = (size_t)p[3] | ((size_t)p[4] << 8);
    size_t total = len + 7;
    if (i + total > buf.size()) break;   // wait for the rest
    uint32_t sum = 0;
    for (size_t k = 0; k < len + 5; ++k) sum += p[k];
    uint16_t want = (uint16_t)(p[len + 5] | (p[len + 6] << 8));
    const size_t avail = len + 5;
    if ((uint16_t)sum == want && avail >= OFF_JT_CUR_POS + 48) {
      RobotState s;
      memcpy(s.q, p + OFF_JT_CUR_POS, sizeof s.q);
      s.main_code = rd<int32_t>(p, OFF_MAIN_CODE, avail);
      s.sub_code = rd<int32_t>(p, OFF_SUB_CODE, avail);
      s.mode = rd<uint8_t>(p, OFF_ROBOT_MODE, avail);
      s.estop = rd<uint8_t>(p, OFF_ESTOP, avail);
      s.safety0 = rd<uint8_t>(p, OFF_SAFETY0, avail);
      s.safety1 = rd<uint8_t>(p, OFF_SAFETY1, avail);
      s.enabled = rd<int32_t>(p, OFF_ENABLE, avail);
      s.t = now();
      {
        std::lock_guard<std::mutex> lk(mu_);
        st_ = s;
      }
      if (cb_) cb_(s);
      i += total;
    } else {
      ++bad_;   // bad checksum or a false 5A5A: skip one byte and resync
      i += 1;
    }
  }
  buf.erase(0, i);
}

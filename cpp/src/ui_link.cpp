#include "ui_link.hpp"

#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>

namespace {
int link_fd() {
  static const int fd = [] {
    const char* e = getenv("FR5_UI_FD");
    if (!e || !*e) return -1;
    char* end = nullptr;
    long v = strtol(e, &end, 10);
    if (*end || v < 0) return -1;
    int t = 0;
    socklen_t len = sizeof t;
    if (getsockopt((int)v, SOL_SOCKET, SO_TYPE, &t, &len) != 0 || t != SOCK_SEQPACKET) return -1;
    return (int)v;
  }();
  return fd;
}
}  // namespace

namespace ui {

bool active() { return link_fd() >= 0; }

void send(const std::string& json) {
  int fd = link_fd();
  if (fd < 0) return;
  ssize_t r;
  do r = ::send(fd, json.data(), json.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
  while (r < 0 && errno == EINTR);
}

std::vector<std::string> poll() {
  std::vector<std::string> out;
  int fd = link_fd();
  if (fd < 0) return out;
  char buf[4096];
  for (;;) {
    ssize_t n = ::recv(fd, buf, sizeof buf, MSG_DONTWAIT);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;
    out.emplace_back(buf, (size_t)n);
  }
  return out;
}

}  // namespace ui

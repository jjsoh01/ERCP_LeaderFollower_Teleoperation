// Web UI server: run the FR5 programs from a browser, change options and live tuning, and
// watch the robot pose in 3D.  Listens on 127.0.0.1 only (this PC).
//   cpp/build/fr5_web            then open http://127.0.0.1:8000
//
// - static files from cpp/web (index.html, app.js, three.js, FR5 model)
// - one WebSocket (/ws) per browser tab, JSON messages both ways
// - programs run in a pseudo-terminal (same output and keys as in a terminal), with the
//   Fairino folder as working directory; one at a time
// - each program also gets a socket (FR5_UI_FD, see src/ui_link.hpp) for live values and
//   web commands (tuning, save, re-zero)
// - while no program uses the robot, the server reads the state stream (20004) itself
//   for the 3D view; it lets go of it before a program that drives the robot starts
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pty.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "fr_state.hpp"
#include "tuner.hpp"
#include "util.hpp"

namespace {

// ---- SHA-1 + base64 (WebSocket handshake only) ----------------------------------------
std::string sha1(const std::string& msg) {
  uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
  std::string m = msg;
  uint64_t bits = (uint64_t)msg.size() * 8;
  m += (char)0x80;
  while (m.size() % 64 != 56) m += (char)0;
  for (int i = 7; i >= 0; --i) m += (char)((bits >> (8 * i)) & 0xff);
  auto rol = [](uint32_t x, int n) { return (x << n) | (x >> (32 - n)); };
  for (size_t off = 0; off < m.size(); off += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i)
      w[i] = (uint32_t)(uint8_t)m[off + 4 * i] << 24 | (uint32_t)(uint8_t)m[off + 4 * i + 1] << 16 |
             (uint32_t)(uint8_t)m[off + 4 * i + 2] << 8 | (uint32_t)(uint8_t)m[off + 4 * i + 3];
    for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; ++i) {
      uint32_t f, k;
      if (i < 20) f = (b & c) | (~b & d), k = 0x5A827999;
      else if (i < 40) f = b ^ c ^ d, k = 0x6ED9EBA1;
      else if (i < 60) f = (b & c) | (b & d) | (c & d), k = 0x8F1BBCDC;
      else f = b ^ c ^ d, k = 0xCA62C1D6;
      uint32_t t = rol(a, 5) + f + e + k + w[i];
      e = d, d = c, c = rol(b, 30), b = a, a = t;
    }
    h[0] += a, h[1] += b, h[2] += c, h[3] += d, h[4] += e;
  }
  std::string out;
  for (uint32_t v : h)
    for (int i = 3; i >= 0; --i) out += (char)((v >> (8 * i)) & 0xff);
  return out;
}

std::string base64(const std::string& s) {
  static const char* T = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string o;
  size_t i = 0;
  for (; i + 2 < s.size(); i += 3) {
    uint32_t v = (uint8_t)s[i] << 16 | (uint8_t)s[i + 1] << 8 | (uint8_t)s[i + 2];
    o += T[v >> 18], o += T[(v >> 12) & 63], o += T[(v >> 6) & 63], o += T[v & 63];
  }
  if (i + 1 == s.size()) {
    uint32_t v = (uint8_t)s[i] << 16;
    o += T[v >> 18], o += T[(v >> 12) & 63], o += "==";
  } else if (i + 2 == s.size()) {
    uint32_t v = (uint8_t)s[i] << 16 | (uint8_t)s[i + 1] << 8;
    o += T[v >> 18], o += T[(v >> 12) & 63], o += T[(v >> 6) & 63], o += '=';
  }
  return o;
}

std::string lower(std::string s) {
  for (auto& c : s) c = (char)tolower((unsigned char)c);
  return s;
}

bool read_file(const std::string& path, std::string& out) {
  struct stat st;
  if (stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return false;
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::ostringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}

std::string mime(const std::string& path) {
  auto ext = lower(path.substr(path.find_last_of('.') + 1));
  if (ext == "html") return "text/html; charset=utf-8";
  if (ext == "js") return "text/javascript; charset=utf-8";
  if (ext == "css") return "text/css; charset=utf-8";
  if (ext == "json") return "application/json";
  if (ext == "svg") return "image/svg+xml";
  if (ext == "png") return "image/png";
  if (ext == "urdf" || ext == "xml") return "application/xml";
  return "application/octet-stream";
}

std::string dirname_of(const std::string& p) {
  auto k = p.find_last_of('/');
  return k == std::string::npos ? "." : p.substr(0, k);
}

std::string real(const std::string& p) {
  char b[PATH_MAX];
  return realpath(p.c_str(), b) ? std::string(b) : p;
}

void set_nonblock(int fd) { fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK); }

volatile sig_atomic_t g_quit = 0;

// ---- state ----------------------------------------------------------------------------
struct Client {
  int fd = -1;
  std::string in, out;
  bool ws = false, close_after_write = false, dead = false;
  std::string frag;   // fragmented WebSocket message
};

struct Child {
  pid_t pid = -1;
  int pty = -1, ui = -1;
  std::string prog, cmdline;
  bool robot = false;
  double t_start = 0, t_sigint = 0;
  std::string utf8_tail;
};

struct Server {
  int port = 8000;
  std::string ip, bin_dir, web_dir, root_dir;
  int listen_fd = -1;
  std::vector<std::unique_ptr<Client>> clients;
  Child child;
  StateStream monitor;
  double t_q = 0, t_status = 0, last_q_t = 0;
  std::string log;                      // recent program output, replayed to new tabs
  std::vector<std::string> prog_names;  // programs offered
  std::map<std::string, Json> progs;    // name -> --describe output
  std::string programs_json = "[]";
  std::string last_proc_json = "{\"type\": \"proc\", \"running\": false}";
  bool sim = false;   // run the *_sim builds (fake robot + sensor), no robot connection
  std::string exe(const std::string& prog) const { return bin_dir + "/" + prog + (sim ? "_sim" : ""); }

  // -- WebSocket send --
  static std::string ws_frame(const std::string& payload, int opcode = 1) {
    std::string f;
    f += (char)(0x80 | opcode);
    size_t n = payload.size();
    if (n < 126) {
      f += (char)n;
    } else if (n < 65536) {
      f += (char)126, f += (char)(n >> 8), f += (char)(n & 0xff);
    } else {
      f += (char)127;
      for (int i = 7; i >= 0; --i) f += (char)((n >> (8 * i)) & 0xff);
    }
    return f + payload;
  }
  void send_ws(Client& c, const std::string& msg) {
    if (c.dead) return;
    if (c.out.size() > (16u << 20)) {   // tab not reading: drop it
      c.dead = true;
      return;
    }
    c.out += ws_frame(msg);
  }
  void broadcast(const std::string& msg) {
    for (auto& c : clients)
      if (c->ws) send_ws(*c, msg);
  }
  void add_log(const std::string& text) {
    log += text;
    if (log.size() > 256 * 1024) log.erase(0, log.size() - 192 * 1024);
    broadcast("{\"type\": \"log\", \"text\": " + json_str(text) + "}");
  }

  // -- programs --
  void describe_programs() {
    std::string arr = "[";
    for (const auto& name : prog_names) {
      std::string path = exe(name);
      if (access(path.c_str(), X_OK) != 0) continue;
      FILE* p = popen((path + " --describe 2>/dev/null").c_str(), "r");
      if (!p) continue;
      std::string out;
      char b[4096];
      size_t n;
      while ((n = fread(b, 1, sizeof b, p)) > 0) out.append(b, n);
      pclose(p);
      try {
        progs[name] = Json::parse(out);
        arr += (arr.size() > 1 ? ", " : "") + out.substr(0, out.find_last_not_of(" \r\n") + 1);
      } catch (const std::exception&) {
        fprintf(stderr, "%s --describe: bad output\n", name.c_str());
      }
    }
    programs_json = arr + "]";
  }

  // does this run drive / connect to the robot? (then the server must let go of 20004)
  static bool uses_robot(const std::string& prog, const std::map<std::string, std::string>& args) {
    if (prog == "alrobot_ft") return false;
    if (args.count("--dry")) return false;
    if (prog == "fr5_latency" && args.count("--analyse")) return false;
    return true;
  }

  std::string start_child(const Json& msg) {
    if (child.pid > 0) return "a program is already running";
    const Json* pj = msg.get("prog");
    if (!pj || pj->t != Json::Str || !progs.count(pj->s)) return "unknown program";
    const std::string prog = pj->s;
    std::map<std::string, std::string> args;   // validated against the program's own options
    std::map<std::string, bool> is_flag;
    for (const auto& o : progs[prog].at("options").a) is_flag[o.at("name").s] = o.at("flag").b;
    if (const Json* a = msg.get("args")) {
      for (const auto& kv : a->o) {
        auto it = is_flag.find(kv.first);
        if (it == is_flag.end()) return "unknown option " + kv.first;
        if (it->second) {
          if (kv.second.t == Json::Bool && kv.second.b) args[kv.first] = "";
        } else {
          std::string v = kv.second.t == Json::Str ? kv.second.s
                          : kv.second.t == Json::Num ? fmt("%g", kv.second.n) : "";
          if (v.empty()) continue;
          if (v.size() > 200 || v.find('\n') != std::string::npos) return "bad value for " + kv.first;
          args[kv.first] = v;
        }
      }
    }
    std::vector<std::string> argv_s = {exe(prog)};
    std::string cmdline = "cpp/build/" + prog;
    for (const auto& kv : args) {
      argv_s.push_back(kv.first);
      cmdline += " " + kv.first;
      if (!is_flag[kv.first]) {
        argv_s.push_back(kv.second);
        cmdline += " " + kv.second;
      }
    }
    const bool robot = !sim && uses_robot(prog, args);
    if (robot) monitor.stop();

    int sv[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sv) != 0) return "socketpair failed";
    winsize wsz{};
    wsz.ws_row = 50;
    wsz.ws_col = 200;
    int master = -1;
    pid_t pid = forkpty(&master, nullptr, nullptr, &wsz);
    if (pid < 0) {
      close(sv[0]);
      close(sv[1]);
      if (robot) monitor.start(ip, 0);
      return "forkpty failed";
    }
    if (pid == 0) {   // child
      if (chdir(root_dir.c_str()) != 0) _exit(126);
      if (sv[1] == 3) fcntl(3, F_SETFD, 0);
      else dup2(sv[1], 3);   // dup2 clears close-on-exec
      setenv("FR5_UI_FD", "3", 1);
      std::vector<char*> av;
      for (auto& s : argv_s) av.push_back((char*)s.c_str());
      av.push_back(nullptr);
      execv(av[0], av.data());
      _exit(127);
    }
    close(sv[1]);
    set_nonblock(master);
    set_nonblock(sv[0]);
    child = Child{};
    child.pid = pid;
    child.pty = master;
    child.ui = sv[0];
    child.prog = prog;
    child.cmdline = cmdline;
    child.robot = robot;
    child.t_start = now();
    add_log("\n$ " + cmdline + "\n");
    last_proc_json = "{\"type\": \"proc\", \"running\": true, \"prog\": " + json_str(prog) +
                     ", \"cmd\": " + json_str(cmdline) + ", \"robot\": " + (robot ? "true" : "false") + "}";
    broadcast(last_proc_json);
    return "";
  }

  void read_pty() {
    char b[8192];
    for (;;) {
      ssize_t n = read(child.pty, b, sizeof b);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) break;
      std::string s = child.utf8_tail + std::string(b, (size_t)n);
      child.utf8_tail.clear();
      // keep an incomplete UTF-8 character for the next read
      size_t k = s.size(), back = 0;
      while (k > 0 && back < 4 && ((uint8_t)s[k - 1] & 0xC0) == 0x80) --k, ++back;
      if (k > 0) {
        uint8_t lead = (uint8_t)s[k - 1];
        size_t need = lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3 : lead >= 0xC0 ? 2 : 1;
        if (need > back + 1) {
          child.utf8_tail = s.substr(k - 1);
          s.resize(k - 1);
        }
      }
      s.erase(std::remove(s.begin(), s.end(), '\r'), s.end());
      if (!s.empty()) add_log(s);
    }
  }

  void read_ui() {
    char b[65536];
    for (;;) {
      ssize_t n = recv(child.ui, b, sizeof b, MSG_DONTWAIT);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) break;
      if (b[0] == '{') broadcast(std::string(b, (size_t)n));
    }
  }

  void reap_child() {
    if (child.pid <= 0) return;
    int status = 0;
    pid_t r = waitpid(child.pid, &status, WNOHANG);
    if (r != child.pid) return;
    read_pty();
    read_ui();
    close(child.pty);
    close(child.ui);
    int code = WIFEXITED(status) ? WEXITSTATUS(status) : -WTERMSIG(status);
    add_log(fmt("[%s finished, exit code %d]\n", child.prog.c_str(), code));
    last_proc_json = fmt("{\"type\": \"proc\", \"running\": false, \"prog\": %s, \"code\": %d}",
                         json_str(child.prog).c_str(), code);
    broadcast(last_proc_json);
    bool robot = child.robot;
    child = Child{};
    if (robot) monitor.start(ip, 0);
  }

  // -- browser messages --
  void on_message(Client& c, const std::string& text) {
    Json m;
    try {
      m = Json::parse(text);
    } catch (const std::exception&) {
      return;
    }
    const Json* t = m.get("type");
    if (!t || t->t != Json::Str) return;
    const std::string& type = t->s;
    if (type == "start") {
      std::string err = start_child(m);
      if (!err.empty()) send_ws(c, "{\"type\": \"error\", \"text\": " + json_str(err) + "}");
    } else if (type == "stop") {
      if (child.pid > 0) {
        kill(child.pid, SIGINT);
        child.t_sigint = now();
      }
    } else if (type == "kill") {
      if (child.pid > 0) kill(child.pid, SIGKILL);
    } else if (type == "key") {
      const Json* d = m.get("data");
      if (child.pid > 0 && d && d->t == Json::Str && d->s.size() <= 64) {
        ssize_t w = write(child.pty, d->s.data(), d->s.size());
        (void)w;
      }
    } else if (type == "cmd") {   // forwarded as is; the program's Tuner reads "cmd"
      if (child.pid > 0) send(child.ui, text.data(), text.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
    } else if (type == "clear_log") {
      log.clear();
    }
  }

  void send_hello(Client& c) {
    bool model = file_exists(web_dir + "/model/fr5.urdf");
    send_ws(c, "{\"type\": \"hello\", \"programs\": " + programs_json + ", \"schema\": " + Tuner::schema_json() +
                   ", \"ip\": " + json_str(ip) + ", \"model\": " + (model ? "true" : "false") +
                   ", \"root\": " + json_str(root_dir) + ", \"sim\": " + (sim ? "true" : "false") +
                   ", \"log\": " + json_str(log) + "}");
    send_ws(c, last_proc_json);
  }

  // -- HTTP --
  bool host_ok(const std::string& host) const {
    std::string p = ":" + std::to_string(port);
    return host == "127.0.0.1" + p || host == "localhost" + p || host == "[::1]" + p;
  }

  void http_error(Client& c, int code, const char* text) {
    std::string body = fmt("%d %s\n", code, text);
    c.out += fmt("HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
                 code, text, body.size()) + body;
    c.close_after_write = true;
  }

  void on_http(Client& c) {
    size_t end = c.in.find("\r\n\r\n");
    if (end == std::string::npos) {
      if (c.in.size() > 16384) c.dead = true;
      return;
    }
    std::string head = c.in.substr(0, end);
    c.in.erase(0, end + 4);
    std::istringstream hs(head);
    std::string line, method, path, ver;
    std::getline(hs, line);
    std::istringstream(line) >> method >> path >> ver;
    std::map<std::string, std::string> h;
    while (std::getline(hs, line)) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      auto k = line.find(':');
      if (k == std::string::npos) continue;
      std::string v = line.substr(k + 1);
      v.erase(0, v.find_first_not_of(' '));
      h[lower(line.substr(0, k))] = v;
    }
    // only pages served from this PC's own address (blocks DNS-rebinding / other sites)
    if (!host_ok(h["host"])) return http_error(c, 403, "Forbidden");
    if (method != "GET") return http_error(c, 405, "Method Not Allowed");
    auto q = path.find('?');
    if (q != std::string::npos) path.resize(q);

    if (path == "/ws") {
      const std::string origin = h["origin"];
      if (!origin.empty() && !host_ok(origin.substr(origin.find("//") == std::string::npos ? 0 : origin.find("//") + 2)))
        return http_error(c, 403, "Forbidden");
      if (lower(h["upgrade"]) != "websocket" || h["sec-websocket-key"].empty())
        return http_error(c, 400, "Bad Request");
      std::string accept = base64(sha1(h["sec-websocket-key"] + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"));
      c.out += "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               "Sec-WebSocket-Accept: " + accept + "\r\n\r\n";
      c.ws = true;
      send_hello(c);
      return;
    }
    if (path == "/") path = "/index.html";
    if (path.find("..") != std::string::npos || path.find('%') != std::string::npos || path[0] != '/')
      return http_error(c, 404, "Not Found");
    std::string body;
    if (!read_file(web_dir + path, body)) return http_error(c, 404, "Not Found");
    c.out += fmt("HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %zu\r\nCache-Control: no-cache\r\n"
                 "Connection: close\r\n\r\n", mime(path).c_str(), body.size()) + body;
    c.close_after_write = true;
  }

  void on_ws_data(Client& c) {
    while (c.in.size() >= 2) {
      const uint8_t b0 = c.in[0], b1 = c.in[1];
      const int op = b0 & 0x0f;
      const bool fin = b0 & 0x80, masked = b1 & 0x80;
      uint64_t len = b1 & 0x7f;
      size_t p = 2;
      if (len == 126) {
        if (c.in.size() < 4) return;
        len = (uint8_t)c.in[2] << 8 | (uint8_t)c.in[3];
        p = 4;
      } else if (len == 127) {
        if (c.in.size() < 10) return;
        len = 0;
        for (int i = 0; i < 8; ++i) len = len << 8 | (uint8_t)c.in[2 + i];
        p = 10;
      }
      if (!masked || len > (1u << 20)) {   // browsers always mask; nothing big expected
        c.dead = true;
        return;
      }
      if (c.in.size() < p + 4 + len) return;
      const char* mk = c.in.data() + p;
      std::string data = c.in.substr(p + 4, (size_t)len);
      for (size_t i = 0; i < data.size(); ++i) data[i] ^= mk[i % 4];
      c.in.erase(0, p + 4 + (size_t)len);
      if (op == 8) {   // close
        c.out += ws_frame("", 8);
        c.close_after_write = true;
        return;
      }
      if (op == 9) {
        c.out += ws_frame(data, 10);
        continue;
      }
      if (op == 1 || op == 0) {
        c.frag += data;
        if (fin) {
          std::string msg;
          msg.swap(c.frag);
          on_message(c, msg);
        }
      }
    }
  }

  void on_readable(Client& c) {
    char b[16384];
    for (;;) {
      ssize_t n = recv(c.fd, b, sizeof b, MSG_DONTWAIT);
      if (n < 0 && errno == EINTR) continue;
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
      if (n <= 0) {
        c.dead = true;
        return;
      }
      c.in.append(b, (size_t)n);
    }
    if (c.ws) on_ws_data(c);
    else on_http(c);
  }

  void on_writable(Client& c) {
    while (!c.out.empty()) {
      ssize_t n = send(c.fd, c.out.data(), c.out.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
      if (n < 0 && errno == EINTR) continue;
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
      if (n <= 0) {
        c.dead = true;
        return;
      }
      c.out.erase(0, (size_t)n);
    }
    if (c.close_after_write) c.dead = true;
  }

  // -- periodic: robot pose from the server's own state connection --
  void tick() {
    double t = now();
    if (child.pid > 0 && child.t_sigint > 0 && t - child.t_sigint > 5.0) {
      add_log("[no exit 5 s after Ctrl+C: use Kill if it hangs]\n");
      child.t_sigint = 0;
    }
    if (!monitor.running()) return;
    RobotState s = monitor.latest();
    bool online = s.t > 0 && t - s.t < 0.5;
    if (online && t - t_q >= 0.04 && s.t != last_q_t) {
      t_q = t;
      last_q_t = s.t;
      broadcast(fmt("{\"type\": \"q\", \"src\": \"monitor\", \"q\": [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]}", s.q[0],
                    s.q[1], s.q[2], s.q[3], s.q[4], s.q[5]));
    }
    if (t - t_status >= 0.5) {
      t_status = t;
      broadcast(fmt("{\"type\": \"robot\", \"online\": %s, \"estop\": %d, \"enabled\": %d, \"mode\": %d, "
                    "\"err\": [%d, %d], \"safety\": %d}",
                    online ? "true" : "false", s.estop, s.enabled, s.mode, s.main_code, s.sub_code,
                    (s.safety0 == 1 || s.safety1 == 1) ? 1 : 0));
    }
  }

  void run() {
    while (!g_quit) {
      std::vector<pollfd> pf;
      pf.push_back({listen_fd, POLLIN, 0});
      int pty_i = -1, ui_i = -1;
      if (child.pid > 0) {
        pty_i = (int)pf.size();
        pf.push_back({child.pty, POLLIN, 0});
        ui_i = (int)pf.size();
        pf.push_back({child.ui, POLLIN, 0});
      }
      const size_t cbase = pf.size();
      for (auto& c : clients) pf.push_back({c->fd, (short)(POLLIN | (c->out.empty() ? 0 : POLLOUT)), 0});
      int r = poll(pf.data(), pf.size(), 20);
      if (r < 0 && errno != EINTR) break;
      if (r > 0) {
        if (pf[0].revents & POLLIN) {
          for (;;) {
            int fd = accept4(listen_fd, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (fd < 0) break;
            auto c = std::make_unique<Client>();
            c->fd = fd;
            clients.push_back(std::move(c));
          }
        }
        if (pty_i >= 0 && (pf[pty_i].revents & (POLLIN | POLLHUP))) read_pty();
        if (ui_i >= 0 && (pf[ui_i].revents & POLLIN)) read_ui();
        for (size_t i = cbase; i < pf.size(); ++i) {
          Client& c = *clients[i - cbase];
          if (pf[i].revents & (POLLIN | POLLHUP | POLLERR)) on_readable(c);
        }
      }
      reap_child();
      tick();
      for (auto& c : clients)
        if (!c->out.empty() && !c->dead) on_writable(*c);
      for (auto it = clients.begin(); it != clients.end();) {
        if ((*it)->dead) {
          close((*it)->fd);
          it = clients.erase(it);
        } else {
          ++it;
        }
      }
    }
  }
};

}  // namespace

int main(int argc, char** argv) {
  Args ap("fr5_web", "Web UI for the FR5 hand-guiding programs (http://127.0.0.1:PORT, this PC only)");
  ap.opt("--port", "8000", "HTTP port (listens on 127.0.0.1 only)");
  ap.opt("--ip", "192.168.58.2", "robot controller IP (for the live pose)");
  ap.flag("--sim", "demo without hardware: fake robot + scripted sensor (the *_sim test builds)");
  ap.opt("--root", "", "working folder for the programs (with ft_axes.json ...); default: the Fairino folder");
  ap.parse(argc, argv);

  Server s;
  s.port = (int)ap.integer("--port");
  s.ip = ap.str("--ip");
  s.bin_dir = dirname_of(real("/proc/self/exe"));
  s.web_dir = real(s.bin_dir + "/../web");
  s.root_dir = ap.str("--root").empty() ? real(s.bin_dir + "/../..") : real(ap.str("--root"));
  if (!file_exists(s.web_dir + "/index.html")) {
    fprintf(stderr, "web files not found in %s\n", s.web_dir.c_str());
    return 1;
  }
  s.sim = ap.on("--sim");
  s.prog_names = s.sim ? std::vector<std::string>{"fr5_ft_drag", "fr5_check"}
                       : std::vector<std::string>{"fr5_ft_drag", "fr5_check", "fr5_latency", "alrobot_ft"};
  s.describe_programs();

  signal(SIGPIPE, SIG_IGN);
  struct sigaction sa{};
  sa.sa_handler = [](int) { g_quit = 1; };
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);

  s.listen_fd = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  int one = 1;
  setsockopt(s.listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons((uint16_t)s.port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(s.listen_fd, (sockaddr*)&a, sizeof a) != 0 || listen(s.listen_fd, 16) != 0) {
    fprintf(stderr, "cannot listen on 127.0.0.1:%d (%s)\n", s.port, strerror(errno));
    return 1;
  }
  if (!s.sim) s.monitor.start(s.ip, 0);
  printf("FR5 web UI: http://127.0.0.1:%d   (programs run in %s, %s)   Ctrl+C to quit\n", s.port,
         s.root_dir.c_str(), s.sim ? "SIMULATION: fake robot + sensor" : ("robot " + s.ip).c_str());
  fflush(stdout);
  s.run();

  if (s.child.pid > 0) {   // let a running program stop the robot cleanly
    printf("stopping %s ...\n", s.child.prog.c_str());
    kill(s.child.pid, SIGINT);
    for (int i = 0; i < 100 && waitpid(s.child.pid, nullptr, WNOHANG) == 0; ++i) usleep(50000);
    if (waitpid(s.child.pid, nullptr, WNOHANG) == 0) kill(s.child.pid, SIGKILL);
  }
  s.monitor.stop();
  printf("bye\n");
  return 0;
}

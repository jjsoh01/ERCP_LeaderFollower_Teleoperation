#include "ft_sensor.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "util.hpp"

const FTCmd FT_CMDS[] = {
    {"model", 0x01, "RDMN", -1},     // Read Model Name (reply length unknown)
    {"serial", 0x05, "RDSN", -1},    // Read Serial Number (reply length unknown)
    {"fw", 0x09, "RDFV", 16},        // Read FW Version, ASCII in bytes [5..12]
    {"present", 0x0A, "PRES", 8},    // Device Present, sensor ID in byte [2]
    {"reset", 0x0B, "REST", -1},     // Device Reset
    {"ft", 0x0D, "RDTQ", 34},        // Read F/T Data Output
    {"status", 0x14, "RDST", -1},    // Read Current Status
    {"overload", 0x12, "RDOV", -1},  // Read Count of Overload Occurrence
    {nullptr, 0, nullptr, 0},
};

const FTCmd& ft_cmd(const std::string& name) {
  for (const FTCmd* c = FT_CMDS; c->name; ++c)
    if (name == c->name) return *c;
  throw std::invalid_argument("unknown sensor command " + name);
}

uint16_t ft_crc16(const uint8_t* data, size_t n) {
  uint16_t crc = 0;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k) crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x1021) : (uint16_t)(crc >> 1);
  }
  return crc;
}

Bytes ft_build_request(uint8_t sensor_id, uint8_t cmd, const char* tag, const uint8_t params[4]) {
  Bytes body = {sensor_id, FT_SRC_PC, 0x09, cmd};
  for (int i = 0; i < 4; ++i) body.push_back(params ? params[i] : 0);
  size_t tl = strlen(tag);
  for (size_t i = 0; i < 4; ++i) body.push_back(i < tl ? (uint8_t)tag[i] : 0);
  uint16_t c = ft_crc16(body.data(), body.size());
  Bytes out = {FT_HDR};
  out.insert(out.end(), body.begin(), body.end());
  out.push_back(c >> 8);
  out.push_back(c & 0xFF);
  out.push_back(FT_TAIL);
  return out;
}

std::string ft_check_reply(const Bytes& buf, uint8_t cmd) {
  size_t n = buf.size();
  if (n < 8) return fmt("short (%zu B)", n);
  if (buf[0] != FT_HDR) return "bad header";
  if (buf[n - 1] != FT_TAIL) return "bad tail";
  if (buf[4] != cmd) return fmt("cmd echo 0x%02X != 0x%02X", buf[4], cmd);
  uint16_t want = (uint16_t)((buf[n - 3] << 8) | buf[n - 2]);
  uint16_t got = ft_crc16(buf.data() + 1, n - 4);
  if (want != got) return fmt("crc 0x%04X != 0x%04X", got, want);
  return "";
}

static float le_float(const uint8_t* p) {
  uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  float f;
  memcpy(&f, &u, 4);
  return f;
}

FTData ft_parse(const Bytes& buf) {
  FTData d;
  uint8_t status = buf[5];
  d.fail = status & 0x10;
  d.index = status & 0x0F;
  d.temp = buf[6];
  for (int i = 0; i < 6; ++i) d.ft[i] = le_float(&buf[7 + 4 * i]);
  return d;
}

std::string hex(const Bytes& b) {
  std::string s;
  for (size_t i = 0; i < b.size(); ++i) s += fmt(i ? " %02X" : "%02X", b[i]);
  return s;
}

// ---- serial ports (Linux sysfs; like pyserial list_ports) --------------------------
static std::string read_line(const std::string& path) {
  std::ifstream f(path);
  std::string s;
  std::getline(f, s);
  return s;
}

static std::string real(const std::string& p) {
  char buf[PATH_MAX];
  return realpath(p.c_str(), buf) ? std::string(buf) : std::string();
}

std::vector<PortInfo> list_ports() {
  std::vector<PortInfo> out;
  DIR* d = opendir("/sys/class/tty");
  if (!d) return out;
  while (dirent* e = readdir(d)) {
    std::string name = e->d_name;
    if (name[0] == '.') continue;
    std::string dev = real("/sys/class/tty/" + name + "/device");
    if (dev.empty()) continue;                         // virtual console etc.
    std::string subsys = real(dev + "/subsystem");
    subsys = subsys.substr(subsys.rfind('/') + 1);
    if (subsys == "platform") continue;                // legacy ttyS placeholders
    PortInfo p{"/dev/" + name, "n/a", "n/a", false};
    // walk up to the USB device (has idVendor)
    std::string up = dev;
    for (int k = 0; k < 6 && up.size() > 1; ++k) {
      if (file_exists(up + "/idVendor")) {
        p.usb = true;
        std::string prod = read_line(up + "/product"), man = read_line(up + "/manufacturer");
        p.description = prod.empty() ? name : prod;
        if (!man.empty()) p.description = man + " " + p.description;
        p.hwid = "USB VID:PID=" + read_line(up + "/idVendor") + ":" + read_line(up + "/idProduct");
        std::string sn = read_line(up + "/serial");
        if (!sn.empty()) p.hwid += " SER=" + sn;
        break;
      }
      up = up.substr(0, up.rfind('/'));
    }
    out.push_back(p);
  }
  closedir(d);
  std::sort(out.begin(), out.end(), [](const PortInfo& a, const PortInfo& b) { return a.device < b.device; });
  return out;
}

std::string pick_port(const std::string& port) {
  if (!port.empty()) return port;
  auto all = list_ports();
  std::vector<PortInfo> usb;
  for (auto& p : all)
    if (p.usb) usb.push_back(p);
  if (usb.size() == 1) {
    printf("using %s (%s)\n", usb[0].device.c_str(), usb[0].description.c_str());
    return usb[0].device;
  }
  printf("%s\n", usb.empty() ? "No USB serial port found. Is the box powered and plugged in?"
                             : "Pass --port. Serial ports found:");
  for (auto& p : all) printf("  %-15s %s  [%s]\n", p.device.c_str(), p.description.c_str(), p.hwid.c_str());
  throw Fatal("no sensor port");
}

// FTDI adapters hold short replies for up to latency_timer ms (default 16). A reply takes
// 0.3 ms at 1 Mbps, so 16 ms would cap the sensor at ~60 Hz instead of ~500 Hz. Ask for 1 ms.
static void linux_low_latency(int fd, const std::string& port) {
  serial_struct ss;
  if (ioctl(fd, TIOCGSERIAL, &ss) == 0) {
    ss.flags |= ASYNC_LOW_LATENCY;                     // ftdi_sio -> 1 ms
    ioctl(fd, TIOCSSERIAL, &ss);
  }
  std::string dev = real(port);
  dev = dev.substr(dev.rfind('/') + 1);
  std::string path = "/sys/bus/usb-serial/devices/" + dev + "/latency_timer";
  std::string s = read_line(path);
  if (s.empty()) return;                               // not an FTDI-style adapter
  int val = atoi(s.c_str());
  if (val <= 1) return;
  FILE* f = fopen(path.c_str(), "w");
  if (f && fputs("1", f) >= 0 && fclose(f) == 0) return;
  printf("WARNING: %s = %d ms -> sensor limited to ~%d Hz.\n"
         "  now:       echo 1 | sudo tee %s\n"
         "  permanent: sudo bash setup_ubuntu.sh   (installs a udev rule)\n",
         path.c_str(), val, 1000 / (val + 1), path.c_str());
}

// ---- FTSensor ------------------------------------------------------------------
FTSensor::FTSensor(const std::string& port_, int sensor_id, double timeout)
    : id(sensor_id), port(pick_port(port_)), timeout_(timeout) {
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0 || ioctl(fd_, TIOCEXCL) != 0) {
    std::string e = strerror(errno);
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    throw Fatal("cannot open " + port + ": " + e +
                "\n-> wrong port, another program has it open, or no permission "
                "(sudo usermod -aG dialout $USER, then log out and in)");
  }
  termios tio;
  tcgetattr(fd_, &tio);
  cfmakeraw(&tio);
  tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS | CSIZE);
  tio.c_cflag |= CS8 | CLOCAL | CREAD;
  tio.c_iflag &= ~(IXON | IXOFF | IXANY);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  cfsetispeed(&tio, B1000000);
  cfsetospeed(&tio, B1000000);
  if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
    std::string e = strerror(errno);
    close();
    throw Fatal("cannot set 1 Mbps 8N1 on " + port + ": " + e);
  }
  linux_low_latency(fd_, port);
}

FTSensor::~FTSensor() { close(); }

void FTSensor::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

void FTSensor::write_all(const Bytes& b) {
  size_t off = 0;
  while (off < b.size()) {
    ssize_t r = ::write(fd_, b.data() + off, b.size() - off);
    if (r > 0) {
      off += r;
    } else if (r < 0 && errno != EAGAIN && errno != EINTR) {
      return;                                          // reply will time out -> counted as error
    } else {
      pollfd p{fd_, POLLOUT, 0};
      poll(&p, 1, 5);
    }
  }
}

Bytes FTSensor::read_n(size_t n) {
  Bytes out;
  out.reserve(n);
  double deadline = now() + timeout_;
  uint8_t tmp[256];
  while (out.size() < n) {
    double left = deadline - now();
    if (left <= 0) break;
    pollfd p{fd_, POLLIN, 0};
    int pr = poll(&p, 1, (int)(left * 1000.0) + 1);
    if (pr <= 0) {
      if (pr < 0 && errno == EINTR && !g_stop) continue;
      if (pr == 0) continue;                           // loop re-checks the deadline
      break;
    }
    ssize_t r = ::read(fd_, tmp, std::min(sizeof tmp, n - out.size()));
    if (r > 0) out.insert(out.end(), tmp, tmp + r);
    else if (r < 0 && errno != EAGAIN && errno != EINTR) break;
  }
  return out;
}

size_t FTSensor::in_waiting() {
  int n = 0;
  ioctl(fd_, FIONREAD, &n);
  return n > 0 ? (size_t)n : 0;
}

Bytes FTSensor::transact(const std::string& name, int resp_len, int sensor_id) {
  const FTCmd& c = ft_cmd(name);
  if (resp_len < 0) resp_len = c.reply_len;
  tcflush(fd_, TCIFLUSH);                              // reset_input_buffer
  write_all(ft_build_request((uint8_t)(sensor_id < 0 ? id : sensor_id), c.cmd, c.tag));
  if (resp_len < 0) {                                  // unknown length: read whatever arrives
    sleep_s(0.02);
    return read_n(std::max<size_t>(in_waiting(), 1));
  }
  return read_n(resp_len);
}

std::optional<FTData> FTSensor::read_ft() {
  Bytes buf = transact("ft");
  if (buf.size() != 34 || !ft_check_reply(buf, 0x0D).empty()) {
    ++err;
    return std::nullopt;
  }
  FTData d = ft_parse(buf);
  for (int i = 0; i < 6; ++i) d.ft[i] -= bias[i];
  return d;
}

Wrench FTSensor::set_bias(int n) {
  Wrench acc{};
  bias = Wrench{};
  int k = 0;
  double t_good = now();
  while (k < n) {
    check_stop();
    if (auto d = read_ft()) {
      for (int i = 0; i < 6; ++i) acc[i] += d->ft[i];
      ++k;
      t_good = now();
    } else if (now() - t_good > 3.0) {   // the Python version waits forever here
      throw Fatal("F/T sensor on " + port + " gives no replies (3 s)\n"
                  "  -> sensor power / RS485 wiring; check with: cpp/build/alrobot_ft --raw");
    }
  }
  for (int i = 0; i < 6; ++i) bias[i] = acc[i] / n;
  return bias;
}

std::vector<int> FTSensor::scan(int first, int last) {
  std::vector<int> found;
  for (int i = first; i <= last; ++i) {
    check_stop();
    Bytes buf = transact("present", -1, i);
    if (ft_check_reply(buf, 0x0A).empty()) found.push_back(buf[2]);
  }
  return found;
}

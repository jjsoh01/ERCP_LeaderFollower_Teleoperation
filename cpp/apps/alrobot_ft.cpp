// AL.Robot 6-axis F/T sensor (FTR series, RS485) reader -- C++ port of alrobot_ft.py.
// Protocol: see src/ft_sensor.hpp. NOT yet verified on real hardware -- run --info and --raw first.
//
//   alrobot_ft --list                    # show serial ports
//   alrobot_ft --raw                     # auto-pick port if only one; hex dump of one F/T reply
//   alrobot_ft --port /dev/ttyUSB0 --info
//   alrobot_ft --port /dev/ttyUSB0 --scan
//   alrobot_ft --port /dev/ttyUSB0 --rate 500    # stream with software bias
//   alrobot_ft --selftest                # offline frame/CRC check
// Close AL-View / other programs first: only one program can open the port.
// The user needs to be in the 'dialout' group, and FTDI adapters need latency_timer = 1
// (done automatically if allowed, otherwise a hint is printed; see setup_ubuntu.sh).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "ft_sensor.hpp"
#include "util.hpp"

static std::string bytes_repr(const Bytes& b, size_t from, size_t to) {   // like Python b'..'
  std::string s = "b'";
  for (size_t i = from; i < to && i < b.size(); ++i) {
    uint8_t c = b[i];
    if (c == '\\' || c == '\'') s += std::string("\\") + (char)c;
    else if (c >= 32 && c < 127) s += (char)c;
    else s += fmt("\\x%02x", c);
  }
  return s + "'";
}

static void print_ft(const FTData& d) {
  printf("{'fail': %s, 'index': %d, 'temp': %d, 'ft': (%g, %g, %g, %g, %g, %g)}\n", d.fail ? "True" : "False",
         d.index, d.temp, d.ft[0], d.ft[1], d.ft[2], d.ft[3], d.ft[4], d.ft[5]);
}

static int selftest() {
  Bytes req = ft_build_request(0x10, 0x0D, "RDTQ");
  bool ok = req.size() == 16 && req[0] == FT_HDR && req.back() == FT_TAIL;
  // fake F/T reply built with the same rules, then parsed back
  const float vals[6] = {1.5f, -2.25f, 10.0f, 0.125f, -0.5f, 0.0f};
  Bytes payload = {0x0D, 0x13, 27};
  for (float v : vals) {
    uint8_t b[4];
    memcpy(b, &v, 4);   // x86 is little-endian
    payload.insert(payload.end(), b, b + 4);
  }
  Bytes body = {FT_SRC_PC, 0x10, (uint8_t)payload.size()};
  body.insert(body.end(), payload.begin(), payload.end());
  uint16_t c = ft_crc16(body.data(), body.size());
  Bytes rep = {FT_HDR};
  rep.insert(rep.end(), body.begin(), body.end());
  rep.push_back(c >> 8);
  rep.push_back(c & 0xFF);
  rep.push_back(FT_TAIL);
  ok = ok && rep.size() == 34 && ft_check_reply(rep, 0x0D).empty();
  FTData d = ft_parse(rep);
  for (int i = 0; i < 6; ++i) ok = ok && d.ft[i] == vals[i];
  ok = ok && d.index == 3 && d.fail && d.temp == 27;
  if (!ok) {
    printf("selftest FAILED\n");
    return 1;
  }
  printf("RDTQ request: %s\n", hex(req).c_str());
  for (const char* name : {"model", "fw", "present"}) {
    const FTCmd& cmd = ft_cmd(name);
    printf("%-8s: %s\n", name, hex(ft_build_request(0x10, cmd.cmd, cmd.tag)).c_str());
  }
  printf("selftest OK (internal consistency only, not checked against hardware)\n");
  return 0;
}

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  Args ap("alrobot_ft", "AL.Robot FTR F/T sensor reader");
  ap.opt("--port", "", "/dev/ttyUSB0; auto if omitted");
  ap.flag("--list", "list serial ports and exit");
  ap.opt("--id", "0x10", "sensor ID");
  ap.opt("--rate", "200", "poll rate [Hz]");
  ap.flag("--info", "model / firmware / serial");
  ap.flag("--scan", "find sensor IDs 1..255");
  ap.flag("--raw", "hex dump of one F/T reply");
  ap.opt("--stats", "", "SEC: hands off; poll at --rate for SEC s, report rate/noise");
  ap.flag("--selftest", "offline frame/CRC check");
  ap.parse(argc, argv);

  if (ap.on("--selftest")) return selftest();
  if (ap.on("--list")) {
    for (auto& p : list_ports()) printf("%-15s %s  [%s]\n", p.device.c_str(), p.description.c_str(), p.hwid.c_str());
    return 0;
  }
  install_sigint();
  double rate = ap.num("--rate");
  try {
    FTSensor s(ap.str("--port"), (int)ap.integer("--id"));
    try {
      if (ap.on("--scan")) {
        auto ids = s.scan();
        printf("found IDs: [");
        for (size_t i = 0; i < ids.size(); ++i) printf(i ? ", %d" : "%d", ids[i]);
        printf("]\n");
        return 0;
      }
      if (ap.on("--info")) {
        for (const char* name : {"present", "fw", "model", "serial"}) {
          Bytes buf = s.transact(name);
          printf("%-8s <- %s  %s\n", name, hex(buf).c_str(), bytes_repr(buf, 5, 13).c_str());
        }
        return 0;
      }
      if (ap.on("--raw")) {
        Bytes buf = s.transact("ft");
        std::string why = ft_check_reply(buf, 0x0D);
        printf("%zu B: %s | %s\n", buf.size(), hex(buf).c_str(), why.empty() ? "OK" : why.c_str());
        if (buf.size() == 34) print_ft(ft_parse(buf));
        return 0;
      }

      if (ap.given("--stats")) {
        double secs = ap.num("--stats"), period = 1.0 / rate;
        std::vector<Wrench> x;
        long idx_changes = 0, polls = 0;
        int last_idx = -1;
        double t0 = now(), t_next = t0;
        while (now() - t0 < secs) {
          check_stop();
          auto d = s.read_ft();
          ++polls;
          if (d) {
            x.push_back(d->ft);
            if (last_idx >= 0 && d->index != last_idx) ++idx_changes;
            last_idx = d->index;
          }
          t_next += period;
          if (t_next - now() > 0) sleep_until(t_next);
          else t_next = now();
        }
        double el = now() - t0;
        size_t n = x.size();
        printf("polls %ld in %.2f s -> %.0f Hz achieved (asked %.0f), errors %ld\n", polls, el, polls / el, rate, s.err);
        if (n > 1) {
          double fresh = (double)idx_changes / (n - 1);
          printf("new sample on %.0f%% of polls -> sensor update ≈ %.0f Hz (if ~100%%, sensor may be faster than polling)\n",
                 fresh * 100, fresh * polls / el);
          const char* names[6] = {"Fx", "Fy", "Fz", "Tx", "Ty", "Tz"};
          for (int k = 0; k < 6; ++k) {
            double m = 0, lo = INFINITY, hi = -INFINITY, ss = 0;
            for (auto& v : x) m += v[k];
            m /= n;
            for (auto& v : x) {
              ss += (v[k] - m) * (v[k] - m);
              lo = std::min(lo, v[k]);
              hi = std::max(hi, v[k]);
            }
            printf("  %s: mean %9.4f %s  std %.4f  p-p %.4f\n", names[k], m, k < 3 ? "N " : "Nm",
                   std::sqrt(ss / (n - 1)), hi - lo);
          }
        }
        return 0;
      }

      printf("software bias (keep hands off)...\n");
      Wrench b = s.set_bias();
      printf("bias: ['%.3f', '%.3f', '%.3f', '%.3f', '%.3f', '%.3f']\n", b[0], b[1], b[2], b[3], b[4], b[5]);
      double period = 1.0 / rate, t_next = now(), t0 = now();
      long n = 0;
      int every = std::max(1, (int)(rate / 10));
      for (;;) {
        check_stop();
        auto d = s.read_ft();
        ++n;
        if (d && n % every == 0) {
          const Wrench& f = d->ft;
          double hz = n / (now() - t0);
          printf("F[N] %7.2f %7.2f %7.2f | T[Nm] %6.3f %6.3f %6.3f | %dC idx%d %s | %5.0f Hz err %ld\n", f[0], f[1],
                 f[2], f[3], f[4], f[5], d->temp, d->index, d->fail ? "FAIL" : "", hz, s.err);
        }
        t_next += period;
        if (t_next - now() > 0) sleep_until(t_next);
        else t_next = now();
      }
    } catch (const Interrupted&) {
    }
  } catch (const Fatal& e) {
    fprintf(stderr, "%s\n", e.what());
    return 1;
  }
  return 0;
}

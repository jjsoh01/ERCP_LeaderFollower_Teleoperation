// Long ServoJ run that measures how far the robot follows behind the commands, per time
// window. Moves only J6, +-AMP deg, slow sine. Used to see whether the command-to-motion
// delay grows over minutes (controller queue drift).
//   servo_soak [--time 240] [--amp 1] [--period 4] [--out soak.csv]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "robot_io.hpp"
#include "util.hpp"

int main(int argc, char** argv) {
  Args ap("servo_soak", "J6 sine via ServoJ for minutes; prints the delay per window");
  ap.opt("--ip", "192.168.58.2", "robot IP");
  ap.opt("--time", "240", "duration [s]");
  ap.opt("--amp", "1", "J6 amplitude [deg]");
  ap.opt("--period", "4", "sine period [s]");
  ap.opt("--out", "", "CSV: t, q6_cmd, q6_act, servo_ms");
  ap.opt("--pace", "1", "send period = 8 ms x this (SERVO_PACE in robot_io.hpp is the fix)");
  ap.parse(argc, argv);
  install_sigint();
  const double dt = 1.0 / 125.0, T = ap.num("--time"), A = std::min(ap.num("--amp"), 3.0),
               per = std::max(ap.num("--period"), 2.0), pace = ap.num("--pace");

  Robot robot;
  if (int e = robot.connect(ap.str("--ip"))) { printf("connect error %d\n", e); return 1; }
  sleep_s(0.5);
  printf("enable/mode: %d %d\n", robot.enable(1), robot.mode(0));
  sleep_s(0.5);
  Vec6 q0 = stable_q(robot);
  double lo[6], hi[6];
  if (robot.soft_limits(lo, hi) == 0 && (q0[5] - A < lo[5] + 2 || q0[5] + A > hi[5] - 2)) {
    printf("J6 = %.1f too close to its soft limit\n", q0[5]);
    return 1;
  }
  if (int e = robot.servo_start()) { printf("ServoMoveStart %d\n", e); return 1; }
  printf("start q: %s\n", vstr(q0, 2).c_str());

  struct S { double t, qc, qa, ms; };
  std::vector<S> rec;
  rec.reserve((size_t)(T / dt) + 100);
  const double t0 = now();
  double t_next = t0;
  int overrun = 0;
  try {
    while (!g_stop) {
      const double t = now() - t0;
      if (t > T) break;
      const double ramp = std::min({1.0, t / 2.0, (T - t) / 2.0});   // fade in / out
      Vec6 q = q0;
      q[5] += ramp * A * std::sin(2 * M_PI * t / per);
      const double a = now();
      int err = robot.servo_j(q, dt);
      const double ms = (now() - a) * 1e3;
      if (err) { printf("ServoJ error %d\n", err); break; }
      Vec6 qa = robot.actual_q();
      rec.push_back({t, q[5], qa[5], ms});
      t_next += dt * pace;
      if (t_next - now() > 0) sleep_until(t_next);
      else { t_next = now(); ++overrun; }
    }
  } catch (const Interrupted&) {
  }
  robot.servo_end();
  robot.close();

  // delay per window: shift of the command series that best matches the actual series
  const double W = 20.0;
  printf("\n window     delay   rms     servo_ms med/max   loop Hz\n");
  for (double w0 = 0; w0 + W <= rec.back().t + 1e-9; w0 += W) {
    std::vector<const S*> win;
    for (auto& r : rec) if (r.t >= w0 && r.t < w0 + W && std::isfinite(r.qa)) win.push_back(&r);
    if (win.size() < 50) continue;
    double best = 1e9, best_sh = 0;
    for (double sh = 0; sh < 0.8; sh += 0.002) {
      double se = 0; int n = 0;
      size_t j = 0;
      for (auto* r : win) {
        const double tc = r->t - sh;
        while (j + 1 < rec.size() && rec[j + 1].t <= tc) ++j;
        if (rec[j].t > tc || j + 1 >= rec.size()) continue;
        const double f = (tc - rec[j].t) / (rec[j + 1].t - rec[j].t);
        const double qc = rec[j].qc + f * (rec[j + 1].qc - rec[j].qc);
        se += (qc - r->qa) * (qc - r->qa); ++n;
      }
      if (n > 0 && se / n < best) { best = se / n; best_sh = sh; }
    }
    std::vector<double> ms;
    for (auto* r : win) ms.push_back(r->ms);
    std::sort(ms.begin(), ms.end());
    printf("%4.0f-%4.0fs  %4.0f ms  %.3f   %5.2f / %6.2f      %.1f\n", w0, w0 + W, best_sh * 1e3, std::sqrt(best),
           ms[ms.size() / 2], ms.back(), win.size() / W);
  }
  printf("overruns: %d\n", overrun);
  if (!ap.str("--out").empty()) {
    FILE* f = fopen(ap.str("--out").c_str(), "w");
    for (auto& r : rec) fprintf(f, "%.4f,%.4f,%.4f,%.3f\n", r.t, r.qc, r.qa, r.ms);
    fclose(f);
  }
  return 0;
}

// Read-only connection check: connects, reads soft limits and the joint stream for 2 s.
// Sends no enable / mode / motion command, so the robot does not move.
//   cpp/build/robot_probe [ip]
#include <cmath>
#include <cstdio>

#include "robot_io.hpp"

int main(int argc, char** argv) {
  std::string ip = argc > 1 ? argv[1] : "192.168.58.2";
  Robot r;
  double t0 = now();
  int err = r.connect(ip);
  printf("connect %s: %d  (%.0f ms)\n", ip.c_str(), err, (now() - t0) * 1e3);
  if (err) return 1;
  double neg[6], pos[6];
  t0 = now();
  err = r.soft_limits(neg, pos);
  printf("soft limits: err %d (%.1f ms)\n", err, (now() - t0) * 1e3);
  for (int i = 0; i < 6 && !err; ++i) printf("  J%d  %7.1f .. %7.1f\n", i + 1, neg[i], pos[i]);
  int n = 0, nan = 0, changes = 0;
  Vec6 last = r.actual_q();
  t0 = now();
  while (now() - t0 < 2.0) {
    Vec6 q = r.actual_q();
    ++n;
    if (!std::isfinite(q[0])) ++nan;
    else if ((q - last).cwiseAbs().maxCoeff() > 0 || n == 1) ++changes;
    last = q;
    sleep_s(0.008);
  }
  printf("joints [deg]: %s\n", vstr(last, 3).c_str());
  printf("2 s at 125 Hz: %d reads, %d NaN, %d distinct samples\n", n, nan, changes);
  r.close();
  return nan ? 1 : 0;
}

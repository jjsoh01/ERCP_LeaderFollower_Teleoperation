// Helpers built only on the Robot interface (no SDK calls).
#include <algorithm>
#include <cmath>
#include <vector>

#include "robot_io.hpp"

// ---- helpers ----------------------------------------------------------------------
bool q_valid(const Vec6& q) {
  return q.allFinite() && !(q[0] == 0.0 && q[1] == 0.0 && q[2] == 0.0);
}

Vec6 stable_q(Robot& robot, int tries) {
  std::vector<Vec6> good;
  for (int t = 0; t < tries; ++t) {
    check_stop();
    Vec6 q = robot.actual_q();
    if (q_valid(q) && (good.empty() || (q - good.back()).cwiseAbs().maxCoeff() < 0.05)) {
      good.push_back(q);
      if (good.size() == 5) {
        Vec6 med;
        for (int j = 0; j < 6; ++j) {
          double v[5];
          for (int k = 0; k < 5; ++k) v[k] = good[k][j];
          std::sort(v, v + 5);
          med[j] = v[2];
        }
        return med;
      }
    } else {
      good.clear();
    }
    sleep_s(0.01);
  }
  throw Fatal("could not get a stable joint reading from the robot");
}

Vec6 ramp_to(Robot& robot, const Vec6& q_from, const Vec6& q_to, double dt, double speed_dps) {
  int steps = std::max(1, (int)((q_to - q_from).cwiseAbs().maxCoeff() / speed_dps / dt));
  for (int k = 0; k < steps; ++k) {
    check_stop();
    int err = robot.servo_j(q_from + (q_to - q_from) * double(k + 1) / steps, dt);
    if (err) throw std::runtime_error(fmt("ServoJ error %d", err));
    sleep_s(dt);
  }
  return q_to;
}

bool JointMonitor::read(Robot& robot, Vec6& q) {
  q = robot.actual_q();
  if (!q_valid(q) || (q - last_).cwiseAbs().maxCoeff() > jump_) {
    ++bad;
    return false;
  }
  bad = 0;
  last_ = q;
  return true;
}

#include "robot_io.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "robot.h"   // Fairino SDK

struct Robot::Impl : FRRobot {};

Robot::Robot() : r_(new Impl()) {}

Robot::~Robot() { close(); }

int Robot::connect(const std::string& ip) {
  int err = r_->RPC(ip.c_str());
  open_ = err == 0;
  return err;
}

int Robot::enable(int on) { return r_->RobotEnable((uint8_t)on); }
int Robot::mode(int m) { return r_->Mode(m); }
int Robot::servo_start() { return r_->ServoMoveStart(); }
int Robot::servo_end() { return r_->ServoMoveEnd(); }

int Robot::servo_j(const Vec6& q, double cmdT, double filterT, double gain) {
  JointPos jp(q[0], q[1], q[2], q[3], q[4], q[5]);
  ExaxisPos ep(0.0, 0.0, 0.0, 0.0);
  return r_->ServoJ(&jp, &ep, 0.0f, 0.0f, (float)cmdT, (float)filterT, (float)gain);
}

Vec6 Robot::actual_q() {
  ROBOT_STATE_PKG pkg;
  Vec6 q;
  if (r_->GetRobotRealTimeState(&pkg) != 0) {
    q.setConstant(NAN);
    return q;
  }
  for (int i = 0; i < 6; ++i) q[i] = pkg.jt_cur_pos[i];
  return q;
}

int Robot::soft_limits(double neg[6], double pos[6]) {
  float n[6] = {0}, p[6] = {0};
  int err = r_->GetJointSoftLimitDeg(1, n, p);
  for (int i = 0; i < 6; ++i) {
    neg[i] = n[i];
    pos[i] = p[i];
  }
  return err;
}

void Robot::close() {
  if (open_) r_->CloseRPC();
  open_ = false;
}

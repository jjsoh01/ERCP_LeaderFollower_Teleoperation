// Fake robot + fake F/T sensor for an offline loop test (tests/sim_compare.py runs the same
// script through the Python original and compares every ServoJ command).
//   sensor: scripted wrench by sample index (same script as sim_compare.py), then silence
//   robot : actual joints = command from LAG cycles ago; ServoJ targets written to $SIM_OUT
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "ft_sensor.hpp"
#include "robot_io.hpp"
#include "ui_link.hpp"

struct Robot::Impl {};

namespace {
const double Q0[6] = {10.5, -75.2, 100.3, -110.0, -80.0, 30.0};
const double LIM_NEG[6] = {-175, -265, -160, -265, -175, -175};
const double LIM_POS[6] = {175, 85, 160, 85, 175, 40};
constexpr int LAG = 25;
const double OFFSET[6] = {1.0, 2.0, 3.0, 0.1, 0.1, 0.1};
std::vector<Vec6> g_cmd;
long g_sample = 0;

bool script(long i, Wrench& w) {
  w = Wrench{};
  double t = i / 125.0;
  if (i >= 700) return false;
  if (i >= 30 && i < 200) { w[0] = 8.0; w[1] = 3.0; }
  else if (i >= 200 && i < 350) { w[5] = 0.3; }
  else if (i >= 350 && i < 500) { w[0] = 6.0 * std::sin(2 * M_PI * 1.5 * t); w[4] = 0.25; }
  else if (i >= 500 && i < 650) { w[2] = 25.0; w[3] = -0.2; }
  return true;
}
}  // namespace

// ---- fake sensor ----
FTSensor::FTSensor(const std::string& port_, int sensor_id, double timeout)
    : id(sensor_id), port("sim"), timeout_(timeout) {}
FTSensor::~FTSensor() {}
void FTSensor::close() {}
std::optional<FTData> FTSensor::read_ft() {
  Wrench w;
  if (!script(g_sample++, w)) {
    ++err;
    return std::nullopt;
  }
  FTData d{false, 0, 25, w};   // raw = script + OFFSET, minus bias (= OFFSET)
  return d;
}
Wrench FTSensor::set_bias(int n) {
  for (int i = 0; i < 6; ++i) bias[i] = OFFSET[i];
  g_sample = 0;
  return bias;
}

// ---- fake robot ----
Robot::Robot() {}
Robot::~Robot() { close(); }
int Robot::connect(const std::string&) { open_ = true; return 0; }
int Robot::enable(int) { return 0; }
int Robot::mode(int) { return 0; }
int Robot::servo_start() { return 0; }
int Robot::servo_end() { return 0; }
int Robot::servo_j(const Vec6& q, double, double, double) {
  g_cmd.push_back(q);
  if (g_cmd.size() % 5 == 0 && ui::active()) {   // web UI (fr5_web --sim): show the fake robot
    Vec6 a = actual_q();
    ui::send(fmt("{\"type\": \"q\", \"q\": [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]}", a[0], a[1], a[2], a[3], a[4], a[5]));
  }
  return 0;
}
Vec6 Robot::actual_q() {
  if ((int)g_cmd.size() >= LAG) return g_cmd[g_cmd.size() - LAG];
  return Eigen::Map<const Vec6>(Q0);
}
int Robot::soft_limits(double neg[6], double pos[6]) {
  for (int i = 0; i < 6; ++i) {
    neg[i] = LIM_NEG[i];
    pos[i] = LIM_POS[i];
  }
  return 0;
}
void Robot::close() {
  if (!open_) return;
  open_ = false;
  const char* path = getenv("SIM_OUT");   // set by sim_compare.py; not in the web UI demo
  if (!path) return;
  FILE* f = fopen(path, "w");
  for (auto& q : g_cmd) fprintf(f, "%.12f %.12f %.12f %.12f %.12f %.12f\n", q[0], q[1], q[2], q[3], q[4], q[5]);
  fclose(f);
}

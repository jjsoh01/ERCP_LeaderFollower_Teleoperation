// Robot connection: only the calls these programs need.
// Two interchangeable implementations (chosen in CMakeLists.txt):
//   robot_io.cpp      built-in: XML-RPC on 20003 + state stream on 20004 (like Python SDK 2.2.1)
//   robot_io_sdk.cpp  official Fairino C++ SDK (needs firmware with CNDE port 20005)
#pragma once
#include <memory>
#include <string>

#include "util.hpp"

class Robot {
 public:
  Robot();
  ~Robot();
  int connect(const std::string& ip);   // 0 = OK
  int enable(int on);                    // RobotEnable
  int mode(int m);                       // 0 = automatic
  int servo_start();                     // ServoMoveStart
  int servo_end();                       // ServoMoveEnd
  // ServoJ, joint target in deg. acc/vel 0, no external axes (same as the Python calls)
  int servo_j(const Vec6& q_deg, double cmdT, double filterT = 0.0, double gain = 0.0);
  // latest joint position from the state stream [deg]; NaN when the stream is down
  Vec6 actual_q();
  // controller soft limits [deg]; 0 = OK
  int soft_limits(double neg[6], double pos[6]);
  void close();                          // CloseRPC (once)
  // web UI: "src" of the joint values this robot forwards ("" = the main robot, "follower");
  // set before connect()
  std::string ui_src;
 private:
  struct Impl;
  std::unique_ptr<Impl> r_;
  bool open_ = false;
};

// The controller plays ServoJ targets about 0.1 % slower than cmdT: sent every 8.000 ms, the
// lab FR5 needs ~8.008 ms each, so its command queue grows and the robot follows 1 ms later
// every second (measured with tests/servo_soak: 74 ms -> 272 ms in 200 s). Long servo loops
// therefore send every cmdT * SERVO_PACE.
constexpr double SERVO_PACE = 1.001;
// Extra stretch while the measured delay is too long: drains the queue (~4 ms per second).
constexpr double SERVO_DRAIN = 1.005;

// ---- helpers built on Robot (shared by the programs) ---------------------------------
// SDK writes J1..J3 = 0 when a state packet fails its checksum
bool q_valid(const Vec6& q);
// Start pose: 5 consecutive valid readings that agree within 0.05 deg (median)
Vec6 stable_q(Robot& robot, int tries = 40);
// Linear joint ramp with ServoJ. Returns q_to.
Vec6 ramp_to(Robot& robot, const Vec6& q_from, const Vec6& q_to, double dt, double speed_dps = 20.0);

// Filters glitches in the state stream before the tracking check.
class JointMonitor {
 public:
  explicit JointMonitor(const Vec6& q0, double jump_deg = 10.0) : last_(q0), jump_(jump_deg) {}
  bool read(Robot& robot, Vec6& q);   // false = glitch (bad++)
  int bad = 0;
 private:
  Vec6 last_;
  double jump_;
};

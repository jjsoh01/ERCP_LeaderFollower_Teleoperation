// FR5 controller state stream (TCP port 20004), read by a background thread.
// Same packet format the Python SDK 2.2.1 parses (RobotStatePkg, _pack_ = 1):
//   0x5A 0x5A, cnt(u8), len(u16 LE), payload ..., checksum(u16 LE) = byte sum of the
//   len + 5 bytes before it. About 100 packets/s, 1236 bytes each on the lab controller.
// Used by robot_io.cpp (built-in transport) and by the web UI server for the live 3D pose.
#pragma once
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

struct RobotState {
  double q[6] = {0, 0, 0, 0, 0, 0};   // jt_cur_pos [deg]
  uint8_t safety0 = 0, safety1 = 0;   // safety_stop0/1_state (1 = active)
  uint8_t estop = 0;                  // EmergencyStop
  int main_code = 0, sub_code = 0;    // controller fault codes
  int enabled = 0;                    // rbtEnableState
  uint8_t mode = 0;                   // robot_mode: 0 automatic, 1 manual
  double t = -1.0;                    // now() when received; < 0 = never
};

class StateStream {
 public:
  ~StateStream() { stop(); }
  // Connects (and keeps reconnecting) in a thread. Returns true when a first good packet
  // arrived within wait_s (0 = do not wait).
  bool start(const std::string& ip, double wait_s);
  void stop();
  bool running() const { return run_; }
  RobotState latest();
  // called from the reader thread after every good packet (keep it short)
  void on_packet(std::function<void(const RobotState&)> f) { cb_ = std::move(f); }
  long bad_packets() const { return bad_; }

 private:
  void loop();
  void parse(std::string& buf);
  std::string ip_;
  int fd_ = -1;
  std::thread th_;
  std::atomic<bool> run_{false};
  std::mutex mu_;
  RobotState st_;
  std::function<void(const RobotState&)> cb_;
  std::atomic<long> bad_{0};
};

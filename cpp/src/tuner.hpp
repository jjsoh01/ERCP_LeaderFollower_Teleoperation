// Live tuning from the keyboard while the hand-guiding loop runs (Linux terminal).
#pragma once
#include <array>
#include <deque>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <termios.h>

// tunable values, in the order they are saved to ft_tune.json
enum PId {
  P_TRANS_DAMP, P_TRANS_DEADBAND, P_TRANS_MASS, P_J6_DAMP, P_J6_DEADBAND, P_J6_INERTIA,
  P_TILT_DAMP, P_TILT_DEADBAND, P_TILT_INERTIA, P_TRANS_KNEE, P_TRANS_BOOST, P_TRANS_J1_GAIN,
  P_V_MAX, P_W_MAX_J6, P_W_MAX_TILT, P_A_MAX, P_JOINT_SPEED_MAX, P_RADIUS, P_COUNT
};
extern const char* const P_NAMES[P_COUNT];
using Params = std::array<double, P_COUNT>;
int p_index(const std::string& name);   // -1 if unknown

extern const char* const TUNE_HELP;

// Single key presses without Enter: terminal in cbreak mode (restored on exit), or typed
// lines from stdin when it is not a terminal (pipe).
class KeyReader {
 public:
  KeyReader();
  ~KeyReader();
  void restore();
  std::vector<std::string> keys();   // "q", "1", "UP", "LEFT", ... (Hangul jamo mapped back)
 private:
  int fd_ = -1;
  bool have_old_ = false;
  termios old_{};
  std::mutex mu_;
  std::deque<std::string> buf_;
};

class Tuner {
 public:
  Tuner(Params& P, std::string file);
  std::string line(int id) const;
  void print_all() const;
  void save() const;
  std::set<std::string> poll();      // actions for the loop: quit, bias, wobble
  bool status = true;
  // web UI: set one value by name (clamped like the keys); false if the name is unknown
  bool set(const std::string& name, double value);
  std::string values_json() const;   // {"type": "params", "P": {...}, "start": {...}}
  static std::string schema_json();  // tunable items with unit, meaning, range, step
  // web UI {"cmd": "opt", "name": "--no-rot", "value": true|"xy"|1.5}: collected here for the
  // loop to apply (value as text, flags "1"/"0"); the loop clears it
  std::vector<std::pair<std::string, std::string>> opts;
 private:
  Params& P_;
  Params start_;
  std::string file_;
  int sel_ = 0;                      // index into the menu (TUNE_ITEMS)
  KeyReader kb_;
};

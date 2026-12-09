#include "tuner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <map>
#include <poll.h>
#include <thread>
#include <unistd.h>

#include "ui_link.hpp"
#include "util.hpp"

const char* const P_NAMES[P_COUNT] = {
    "trans_damp", "trans_deadband", "trans_mass", "j6_damp", "j6_deadband", "j6_inertia",
    "tilt_damp", "tilt_deadband", "tilt_inertia", "trans_knee", "trans_boost", "trans_j1_gain",
    "v_max", "w_max_j6", "w_max_tilt", "a_max", "joint_speed_max", "radius"};

int p_index(const std::string& name) {
  for (int i = 0; i < P_COUNT; ++i)
    if (name == P_NAMES[i]) return i;
  return -1;
}

namespace {
struct TuneItem {
  const char* key;    // "" = only via , .
  PId id;
  const char* unit;
  const char* meaning;
  bool mul;           // true: x step / / step   false: +- step
  double step;
};
// menu order
const TuneItem TUNE_ITEMS[] = {
    {"1", P_TRANS_DAMP, "N·s/m", "move: lower = lighter (speed per push)", true, 1.2},
    {"2", P_TRANS_DEADBAND, "N", "move: push needed before it starts", true, 1.2},
    {"3", P_TRANS_MASS, "kg", "move: lower = snappier, higher = smoother/coasts", true, 1.2},
    {"4", P_J6_DAMP, "N·m·s/rad", "J6 twist: lower = lighter", true, 1.2},
    {"5", P_J6_DEADBAND, "N·m", "J6 twist needed before it starts", true, 1.2},
    {"6", P_J6_INERTIA, "kg·m²", "J6: lower = snappier, higher = smoother/coasts", true, 1.2},
    {"7", P_TILT_DAMP, "N·m·s/rad", "tilt (tool x/y rotation): lower = lighter", true, 1.2},
    {"8", P_TILT_DEADBAND, "N·m", "tilt torque needed before it starts", true, 1.2},
    {"9", P_TILT_INERTIA, "kg·m²", "tilt: lower = snappier", true, 1.2},
    {"0", P_V_MAX, "mm/s", "move speed cap", true, 1.2},
    {"", P_TRANS_J1_GAIN, "x", "move: sideways around the base (J1 direction) lighter by this", true, 1.2},
    {"", P_TRANS_KNEE, "N", "move: above this push (after deadband) it speeds up faster", true, 1.2},
    {"", P_TRANS_BOOST, "x", "move: how much faster above the knee (1 = linear)", true, 1.2},
    {"", P_W_MAX_J6, "deg/s", "J6 speed cap", true, 1.2},
    {"", P_W_MAX_TILT, "deg/s", "tilt speed cap", true, 1.2},
    {"", P_A_MAX, "m/s²", "move acceleration cap", true, 1.2},
    {"", P_JOINT_SPEED_MAX, "deg/s", "every joint's speed cap (FR5 max 180)", true, 1.2},
    {"", P_RADIUS, "mm", "workspace sphere around the start, 0 = off", false, 50.0},
};
constexpr int N_ITEMS = sizeof(TUNE_ITEMS) / sizeof(TUNE_ITEMS[0]);

void limits_of(PId id, double& lo, double& hi) {
  lo = 1e-4;
  hi = 1e4;
  switch (id) {
    case P_JOINT_SPEED_MAX: lo = 5.0; hi = 170.0; break;
    case P_W_MAX_J6: lo = 5.0; hi = 170.0; break;
    case P_W_MAX_TILT: lo = 5.0; hi = 120.0; break;
    case P_V_MAX: lo = 5.0; hi = 400.0; break;
    case P_A_MAX: lo = 0.1; hi = 6.0; break;
    case P_TRANS_BOOST: lo = 1.0; hi = 10.0; break;
    case P_TRANS_J1_GAIN: lo = 0.3; hi = 5.0; break;
    case P_RADIUS: lo = 0.0; hi = 1500.0; break;
    default: break;
  }
}

// Korean keyboard (Hangul mode) gives jamo for letter keys: map them back
const std::map<std::string, std::string> HANGUL_KEYS = {
    {"ㅂ", "q"}, {"ㄴ", "s"}, {"ㅔ", "p"}, {"ㄱ", "r"}, {"ㅈ", "w"}, {"ㅠ", "b"}, {"ㅍ", "v"}, {"ㅗ", "h"}};

// split UTF-8 text into characters
std::vector<std::string> utf8_chars(const std::string& s) {
  std::vector<std::string> out;
  for (size_t i = 0; i < s.size();) {
    unsigned char c = s[i];
    size_t n = c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : (c >> 3) == 30 ? 4 : 1;
    out.push_back(s.substr(i, n));
    i += n;
  }
  return out;
}
}  // namespace

const char* const TUNE_HELP = R"(
---- live tuning (English input mode) ------------------------------------
 1..9, 0     select:  1 move damp   2 move deadband   3 move mass
                      4 J6 damp     5 J6 deadband     6 J6 inertia
                      7 tilt damp   8 tilt deadband   9 tilt inertia   0 move speed cap
 , .  (or <- ->)  previous / next item (also: J6/tilt/accel/joint speed caps, radius)
 +  -  (or up/down arrows)  change the selected value (x1.2 or /1.2; radius +-50 mm)
 p  print all values     s  save to ft_tune.json (loaded next time)     r  revert to start
 w  anti-wobble on/off   b  re-zero sensor (hands off!)   v  status lines on/off
 h  this help            q / Esc  stop
---------------------------------------------------------------------------)";

// ---- KeyReader ------------------------------------------------------------------
static KeyReader* g_kr = nullptr;
static void restore_at_exit() {
  if (g_kr) g_kr->restore();
}

KeyReader::KeyReader() {
  if (isatty(STDIN_FILENO)) {
    fd_ = STDIN_FILENO;
    if (tcgetattr(fd_, &old_) == 0) {
      have_old_ = true;
      termios t = old_;
      t.c_lflag &= ~(ICANON | ECHO);   // keys arrive at once, no echo, Ctrl+C still works
      t.c_cc[VMIN] = 1;
      t.c_cc[VTIME] = 0;
      tcsetattr(fd_, TCSAFLUSH, &t);
      g_kr = this;
      std::atexit(restore_at_exit);
    }
  } else {
    std::thread([this] {
      std::string line;
      while (std::getline(std::cin, line)) {
        size_t a = line.find_first_not_of(" \t\r\n"), b = line.find_last_not_of(" \t\r\n");
        if (a == std::string::npos) continue;
        std::lock_guard<std::mutex> lk(mu_);
        for (auto& c : utf8_chars(line.substr(a, b - a + 1))) buf_.push_back(c);
      }
    }).detach();
  }
}

KeyReader::~KeyReader() {
  restore();
  if (g_kr == this) g_kr = nullptr;
}

void KeyReader::restore() {
  if (have_old_) {
    tcsetattr(fd_, TCSADRAIN, &old_);
    have_old_ = false;
  }
}

std::vector<std::string> KeyReader::keys() {
  std::vector<std::string> raw;
  if (fd_ >= 0) {
    std::string data;
    char tmp[64];
    for (;;) {
      pollfd p{fd_, POLLIN, 0};
      if (poll(&p, 1, 0) <= 0) break;
      ssize_t r = read(fd_, tmp, sizeof tmp);
      if (r <= 0) break;
      data.append(tmp, r);
    }
    auto ch = utf8_chars(data);
    for (size_t i = 0; i < ch.size(); ++i) {   // arrow keys: ESC [ A..D  (or ESC O A..D)
      if (ch[i] == "\x1b" && i + 2 < ch.size() && (ch[i + 1] == "[" || ch[i + 1] == "O")) {
        const std::string& k = ch[i + 2];
        raw.push_back(k == "A" ? "UP" : k == "B" ? "DOWN" : k == "C" ? "RIGHT" : k == "D" ? "LEFT" : "");
        i += 2;
        continue;
      }
      raw.push_back(ch[i]);
    }
  } else {
    std::lock_guard<std::mutex> lk(mu_);
    while (!buf_.empty()) {
      raw.push_back(buf_.front());
      buf_.pop_front();
    }
  }
  std::vector<std::string> out;
  for (auto& c : raw) {
    if (c.empty()) continue;
    auto h = HANGUL_KEYS.find(c);
    if (h != HANGUL_KEYS.end()) out.push_back(h->second);
    else if (c.size() == 1) out.push_back(std::string(1, (char)tolower((unsigned char)c[0])));
    else out.push_back(c);
  }
  return out;
}

// ---- Tuner ----------------------------------------------------------------------
Tuner::Tuner(Params& P, std::string file) : P_(P), start_(P), file_(std::move(file)) {
  if (ui::active()) ui::send(values_json());
}

bool Tuner::set(const std::string& name, double x) {
  int id = p_index(name);
  if (id < 0 || !std::isfinite(x)) return false;
  double lo, hi;
  limits_of((PId)id, lo, hi);
  P_[id] = (id == P_RADIUS && x <= 0) ? 0.0 : std::clamp(x, lo, hi);
  for (int i = 0; i < N_ITEMS; ++i)
    if (TUNE_ITEMS[i].id == id) printf("==== %s\n", line(i).c_str());
  return true;
}

std::string Tuner::values_json() const {
  std::string o = "{\"type\": \"params\", \"P\": {", st = "\"start\": {";
  for (int i = 0; i < P_COUNT; ++i) {
    o += fmt("%s\"%s\": %.6g", i ? ", " : "", P_NAMES[i], P_[i]);
    st += fmt("%s\"%s\": %.6g", i ? ", " : "", P_NAMES[i], start_[i]);
  }
  return o + "}, " + st + "}}";
}

std::string Tuner::schema_json() {
  std::string o = "[";
  for (int i = 0; i < N_ITEMS; ++i) {
    const TuneItem& it = TUNE_ITEMS[i];
    double lo, hi;
    limits_of(it.id, lo, hi);
    o += fmt("%s{\"name\": \"%s\", \"key\": %s, \"unit\": %s, \"meaning\": %s, \"lo\": %g, \"hi\": %g, "
             "\"mul\": %s, \"step\": %g}",
             i ? ", " : "", P_NAMES[it.id], json_str(it.key).c_str(), json_str(it.unit).c_str(),
             json_str(it.meaning).c_str(), lo, hi, it.mul ? "true" : "false", it.step);
  }
  return o + "]";
}

std::string Tuner::line(int i) const {
  const TuneItem& it = TUNE_ITEMS[i];
  std::string key = it.key[0] ? std::string("[") + it.key + "]" : "[,.]";
  return fmt("%s %s = %.4g %s   (%s)", key.c_str(), P_NAMES[it.id], P_[it.id], it.unit, it.meaning);
}

void Tuner::print_all() const {
  printf("---- current values ----------------------------------------\n");
  for (int i = 0; i < N_ITEMS; ++i) printf(" %s %s\n", i == sel_ ? ">" : " ", line(i).c_str());
}

void Tuner::save() const {
  FILE* f = fopen(file_.c_str(), "w");
  if (!f) {
    printf("==== cannot write %s\n", file_.c_str());
    return;
  }
  fprintf(f, "{\n");
  for (int i = 0; i < P_COUNT; ++i)
    fprintf(f, " \"%s\": %.10g%s\n", P_NAMES[i], std::round(P_[i] * 1e6) / 1e6, i + 1 < P_COUNT ? "," : "");
  fprintf(f, "}");
  fclose(f);
  printf("==== saved %s (loaded automatically next start)\n", file_.c_str());
}

std::set<std::string> Tuner::poll() {
  std::set<std::string> acts;
  bool changed = false;
  for (const std::string& msg : ui::poll()) {   // web UI: {"cmd": "set", "name": .., "value": ..} ...
    try {
      Json j = Json::parse(msg);
      const Json* c = j.get("cmd");
      if (!c || c->t != Json::Str) continue;
      const std::string& cmd = c->s;
      if (cmd == "set") changed |= set(j.at("name").s, j.at("value").num());
      else if (cmd == "save") save();
      else if (cmd == "revert") { P_ = start_; changed = true; printf("==== reverted to the start values\n"); }
      else if (cmd == "quit" || cmd == "bias" || cmd == "wobble") acts.insert(cmd);
      else if (cmd == "params") changed = true;
      else if (cmd == "opt") {
        const Json& v = j.at("value");
        std::string val = v.t == Json::Bool ? (v.b ? "1" : "0")
                          : v.t == Json::Num ? fmt("%g", v.n) : v.t == Json::Str ? v.s : "";
        opts.emplace_back(j.at("name").s, val);
      }
    } catch (const std::exception&) {
    }
  }
  for (const std::string& c : kb_.keys()) {
    PId id = TUNE_ITEMS[sel_].id;
    if (c == "q" || c == "\x1b" || c == "\x03") {
      acts.insert("quit");
    } else if (c == "h") {
      printf("%s\n", TUNE_HELP);
    } else if (c == "p") {
      print_all();
    } else if (c == "s") {
      save();
    } else if (c == "r") {
      P_ = start_;
      printf("==== reverted to the start values\n");
    } else if (c == "w") {
      acts.insert("wobble");
    } else if (c == "b") {
      acts.insert("bias");
    } else if (c == "v") {
      status = !status;
      printf("==== status lines %s\n", status ? "on" : "off");
    } else if (c.size() == 1 && c[0] >= '0' && c[0] <= '9') {
      for (int i = 0; i < N_ITEMS; ++i)
        if (c == TUNE_ITEMS[i].key) sel_ = i;
      printf("==== %s\n", line(sel_).c_str());
    } else if (c == "," || c == "." || c == "<" || c == ">" || c == "LEFT" || c == "RIGHT") {
      int step = (c == "." || c == ">" || c == "RIGHT") ? 1 : -1;
      sel_ = (sel_ + step + N_ITEMS) % N_ITEMS;
      printf("==== %s\n", line(sel_).c_str());
    } else if (c == "+" || c == "=" || c == "-" || c == "_" || c == "UP" || c == "DOWN") {
      bool up = c == "+" || c == "=" || c == "UP";
      const TuneItem& it = TUNE_ITEMS[sel_];
      double x = P_[id];
      if (it.mul) x = up ? x * it.step : x / it.step;
      else x = std::max(x + (up ? it.step : -it.step), 0.0);
      double lo, hi;
      limits_of(id, lo, hi);
      P_[id] = (id == P_RADIUS && x == 0) ? 0.0 : std::clamp(x, lo, hi);
      printf("==== %s\n", line(sel_).c_str());
      changed = true;
    }
    if (c == "r") changed = true;
  }
  if (changed && ui::active()) ui::send(values_json());
  fflush(stdout);
  return acts;
}

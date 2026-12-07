// How late does the FR5 really move after a ServoJ command, and can a setting shorten it?
// C++ port of fr5_latency.py.
//
//   fr5_latency                                   # default: 4 settings, ~30 s, J1 +-3 deg wiggles
//   fr5_latency --configs 0.008:-1,0.008:20       # try other cmdT:gain pairs
//
// Per setting the robot turns J1 by +3 deg and back (0.2 s each way, 3 times). J1 turns about
// the vertical axis, so gravity in the sensor does not change: the only thing the F/T sensor
// feels is the tool being accelerated. Two delays are measured:
//
//   physical delay = command sent -> tool actually accelerates (seen by the F/T sensor)
//                    = the delay in the hand-guiding loop (this one causes the shaking)
//   state delay    = command sent -> joint value reported back by the robot
//
// Settings tried: cmdT (command period) x gain (ServoJ 'gain' argument).
// Also check in the web app: Initial Settings > Basic > Motion Configuration > Motion Filtering >
// Filtering Time. Anything above 0 ms delays every servo command by about that much.
// Clear ~3 cm around the tool, E-stop in reach. UNTESTED on hardware.
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "ft_sensor.hpp"
#include "kinematics.hpp"
#include "realtime.hpp"
#include "robot_io.hpp"
#include "util.hpp"

namespace {
using Row2 = std::array<double, 2>;
using Row4 = std::array<double, 4>;

// Reads the sensor as fast as it answers and timestamps every sample.
class FTThread {
 public:
  explicit FTThread(FTSensor& ft) : ft_(ft) {}
  ~FTThread() { stop(); }
  void start() {
    th_ = std::thread([this] {
      while (on_) {
        if (auto d = ft_.read_ft()) {
          double t = now();
          std::lock_guard<std::mutex> lk(mu_);
          data_.push_back({t, d->ft[0], d->ft[1], d->ft[2]});
        }
      }
    });
  }
  void stop() {
    on_ = false;
    if (th_.joinable()) th_.join();
  }
  size_t size() {
    std::lock_guard<std::mutex> lk(mu_);
    return data_.size();
  }
  std::vector<Row4> since(size_t i0) {
    std::lock_guard<std::mutex> lk(mu_);
    return std::vector<Row4>(data_.begin() + std::min(i0, data_.size()), data_.end());
  }
 private:
  FTSensor& ft_;
  std::atomic<bool> on_{true};
  std::thread th_;
  std::mutex mu_;
  std::vector<Row4> data_;
};

// Offset (deg) and acceleration (deg/s^2) of the commanded joint as functions of t.
struct Profile {
  struct Move { double ts, a, b; };
  std::vector<Move> moves;
  double tm, dur;
  Profile(double amp, double tm_, int reps, double hold0 = 0.6, double hold = 0.7) : tm(tm_) {
    double t = hold0;
    for (int r = 0; r < reps; ++r) {
      moves.push_back({t, 0.0, amp});
      t += tm + hold;
      moves.push_back({t, amp, 0.0});
      t += tm + hold;
    }
    dur = t + 0.3;
  }
  void at(double x, double& pos, double& acc) const {
    pos = 0.0;
    acc = 0.0;
    for (const Move& m : moves) {
      if (x >= m.ts + tm) {
        pos = m.b;
      } else if (x >= m.ts) {
        double s = (x - m.ts) / tm;
        pos = m.a + (m.b - m.a) * (1 - std::cos(M_PI * s)) / 2;
        acc = (m.b - m.a) * (M_PI / tm) * (M_PI / tm) / 2 * std::cos(M_PI * s);
      }
    }
  }
  double pos(double x) const { double p, a; at(x, p, a); return p; }
  double acc(double x) const { double p, a; at(x, p, a); return a; }
};

struct Result {
  std::string name;
  int error = 0;
  std::vector<Row2> cmd, rep;
  std::vector<Row4> sens;
  double q0 = 0, amp = 0, tm = 0;
  int reps = 0;
};

Result run_config(Robot& robot, FTThread& ftt, int joint, double cmdT, double gain, double amp, double tm, int reps) {
  Profile prof(amp, tm, reps);
  Vec6 q0 = stable_q(robot);
  Result r;
  size_t i0 = ftt.size();
  const double t_start = now();
  for (long k = 0;; ++k) {
    check_stop();
    const double t_k = t_start + k * cmdT;
    for (;;) {                                          // pace: sleep, then spin the last ms
      double rem = t_k - now();
      if (rem <= 0) break;
      if (rem > 0.0015) sleep_s(rem - 0.001);
    }
    const double x = t_k - t_start;
    if (x > prof.dur) break;
    Vec6 q = q0;
    q[joint] += prof.pos(x);
    const double t_send = now();
    int err = robot.servo_j(q, cmdT, 0.0, gain);
    if (err) {
      r.error = err;
      return r;
    }
    r.cmd.push_back({t_send - t_start, q[joint]});
    Vec6 qs = robot.actual_q();
    if (q_valid(qs)) r.rep.push_back({now() - t_start, qs[joint]});   // skip SDK glitch frames
  }
  for (const Row4& s : ftt.since(i0)) r.sens.push_back({s[0] - t_start, s[1], s[2], s[3]});
  r.q0 = q0[joint];
  r.amp = amp;
  r.tm = tm;
  r.reps = reps;
  return r;
}

// numpy.interp: xp increasing; outside -> left / right (default: end values)
double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp, double left = NAN,
              double right = NAN) {
  if (x < xp.front()) return std::isnan(left) ? fp.front() : left;
  if (x > xp.back()) return std::isnan(right) ? fp.back() : right;
  size_t j = std::upper_bound(xp.begin(), xp.end(), x) - xp.begin();   // xp[j-1] <= x < xp[j]
  if (j >= xp.size()) return fp.back();
  size_t i = j - 1;
  double t = (x - xp[i]) / (xp[j] - xp[i]);
  return fp[i] + t * (fp[j] - fp[i]);
}

double median(std::vector<double> v) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

double corrcoef(const std::vector<double>& a, const std::vector<double>& b) {
  size_t n = a.size();
  double ma = 0, mb = 0;
  for (size_t i = 0; i < n; ++i) { ma += a[i]; mb += b[i]; }
  ma /= n;
  mb /= n;
  double sab = 0, saa = 0, sbb = 0;
  for (size_t i = 0; i < n; ++i) {
    sab += (a[i] - ma) * (b[i] - mb);
    saa += (a[i] - ma) * (a[i] - ma);
    sbb += (b[i] - mb) * (b[i] - mb);
  }
  return sab / std::sqrt(saa * sbb);   // NaN when a side is constant (like numpy)
}

struct Analysis { double sd, srms, pd, c, famp, rate; };

Analysis analyse(const Result& r) {
  Profile prof(r.amp, r.tm, r.reps);
  std::vector<double> shifts;
  for (int i = 0; i <= 250; ++i) shifts.push_back(i * 0.002);
  Analysis out{};
  // state delay: shift of the command that best matches the reported joint
  std::vector<double> ct, cq;
  for (auto& c : r.cmd) { ct.push_back(c[0]); cq.push_back(c[1]); }
  {
    double best = INFINITY;
    size_t kb = 0;
    for (size_t k = 0; k < shifts.size(); ++k) {
      double ss = 0;
      long m = 0;
      for (auto& p : r.rep) {
        if (std::abs(prof.pos(p[0])) <= 0.05 * r.amp) continue;   // only while moving
        double e = interp(p[0] - shifts[k], ct, cq) - p[1];
        ss += e * e;
        ++m;
      }
      double rms = m ? std::sqrt(ss / m) : NAN;
      if (rms < best) { best = rms; kb = k; }
    }
    out.sd = shifts[kb] * 1000;
    out.srms = best;
  }
  // physical delay: shift of the commanded acceleration that best explains the force
  const size_t N = r.sens.size();
  std::vector<double> ts(N);
  Eigen::MatrixXd F(N, 3);
  for (size_t i = 0; i < N; ++i) {
    ts[i] = r.sens[i][0];
    for (int j = 0; j < 3; ++j) F(i, j) = r.sens[i][j + 1];
  }
  for (int j = 0; j < 3; ++j) {
    std::vector<double> col;
    for (size_t i = 0; i < N; ++i)
      if (ts[i] < 0.5) col.push_back(F(i, j));
    double med = median(col);
    F.col(j).array() -= med;
  }
  std::vector<int> act;
  for (size_t i = 0; i < N; ++i)
    if (std::abs(prof.acc(ts[i])) > 0 || ts[i] > 0.6) act.push_back((int)i);
  Eigen::MatrixXd Fa(act.size(), 3);
  for (size_t i = 0; i < act.size(); ++i) Fa.row(i) = F.row(act[i]);
  Eigen::RowVector3d mean = Fa.colwise().mean();
  Eigen::MatrixXd Fc = Fa.rowwise() - mean;
  Mat3 cov = (Fc.transpose() * Fc) / double(std::max<long>((long)act.size() - 1, 1));
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);                // ascending eigenvalues
  Vec3 dir = es.eigenvectors().col(2);                        // main direction of the force change
  std::vector<double> f1(N), acc_grid(N);
  for (size_t i = 0; i < N; ++i) {
    f1[i] = F.row(i).dot(dir.transpose());
    acc_grid[i] = prof.acc(ts[i]);
  }
  std::vector<double> f1s;
  for (size_t i = 0; i < N; ++i)
    if (ts[i] > 0.3) f1s.push_back(f1[i]);
  double best = -1;
  size_t kb = 0;
  for (size_t k = 0; k < shifts.size(); ++k) {
    std::vector<double> as;
    for (size_t i = 0; i < N; ++i)
      if (ts[i] > 0.3) as.push_back(interp(ts[i] - shifts[k], ts, acc_grid, 0.0));
    double c = corrcoef(f1s, as);
    c = std::isfinite(c) ? std::abs(c) : 0.0;
    if (c > best) { best = c; kb = k; }
  }
  out.pd = shifts[kb] * 1000;
  out.c = best;
  out.famp = std::sqrt(std::max(es.eigenvalues()[2], 0.0)) * 2;
  out.rate = N > 2 ? N / (ts.back() - ts.front()) : 0.0;
  return out;
}

void write_json(const std::string& path, const std::vector<Result>& results) {
  FILE* f = fopen(path.c_str(), "w");
  if (!f) throw Fatal("cannot write " + path);
  fprintf(f, "{");
  for (size_t i = 0; i < results.size(); ++i) {
    const Result& r = results[i];
    fprintf(f, "%s\"%s\": ", i ? ", " : "", r.name.c_str());
    if (r.error) {
      fprintf(f, "{\"error\": %d}", r.error);
      continue;
    }
    fprintf(f, "{\"cmd\": [");
    for (size_t k = 0; k < r.cmd.size(); ++k) fprintf(f, "%s[%.17g, %.17g]", k ? ", " : "", r.cmd[k][0], r.cmd[k][1]);
    fprintf(f, "], \"rep\": [");
    for (size_t k = 0; k < r.rep.size(); ++k) fprintf(f, "%s[%.17g, %.17g]", k ? ", " : "", r.rep[k][0], r.rep[k][1]);
    fprintf(f, "], \"sens\": [");
    for (size_t k = 0; k < r.sens.size(); ++k)
      fprintf(f, "%s[%.17g, %.17g, %.17g, %.17g]", k ? ", " : "", r.sens[k][0], r.sens[k][1], r.sens[k][2],
              r.sens[k][3]);
    fprintf(f, "], \"q0\": %.17g, \"amp\": %.17g, \"tm\": %.17g, \"reps\": %d}", r.q0, r.amp, r.tm, r.reps);
  }
  fprintf(f, "}");
  fclose(f);
}

std::vector<Result> read_json(const std::string& path) {
  Json j = Json::load(path);
  std::vector<Result> out;
  for (const auto& kv : j.o) {
    Result r;
    r.name = kv.first;
    const Json& v = kv.second;
    if (const Json* e = v.get("error")) {
      r.error = (int)e->num();
    } else {
      for (const Json& p : v.at("cmd").a) r.cmd.push_back({p.a.at(0).num(), p.a.at(1).num()});
      for (const Json& p : v.at("rep").a) r.rep.push_back({p.a.at(0).num(), p.a.at(1).num()});
      for (const Json& p : v.at("sens").a)
        r.sens.push_back({p.a.at(0).num(), p.a.at(1).num(), p.a.at(2).num(), p.a.at(3).num()});
      r.q0 = v.at("q0").num();
      r.amp = v.at("amp").num();
      r.tm = v.at("tm").num();
      r.reps = (int)v.at("reps").num();
    }
    out.push_back(std::move(r));
  }
  return out;
}

void print_table(const std::vector<Result>& results) {
  printf("%-24s %15s %6s %7s   %11s %7s   sensor\n", "setting", "physical delay", "(fit)", "force", "state delay", "(rms)");
  for (const Result& r : results) {
    if (r.error) {
      printf("%-24s %15s\n", r.name.c_str(), fmt("refused (error %d)", r.error).c_str());
      continue;
    }
    Analysis a = analyse(r);
    printf("%-24s %12.0f ms %6.2f %5.1f N   %8.0f ms %6.2f°   %4.0f Hz%s\n", r.name.c_str(), a.pd, a.c, a.famp, a.sd,
           a.srms, a.rate, a.c > 0.5 ? "" : "  <- weak fit, trust less");
  }
  printf("\nphysical delay is what makes hand-guiding shake: shorter = can be made lighter.\n");
}
}  // namespace

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  Args ap("fr5_latency", "Measure how late the FR5 moves after ServoJ, per cmdT:gain setting");
  ap.opt("--ip", "192.168.58.2", "robot controller IP");
  ap.opt("--port", "", "sensor serial port (auto if one)");
  ap.opt("--configs", "0.008:0,0.008:-1,0.004:0,0.004:-1", "cmdT:gain pairs, comma separated");
  ap.opt("--joint", "1", "joint to wiggle (1 = J1)");
  ap.opt("--amp", "3.0", "deg");
  ap.opt("--tm", "0.2", "seconds per move");
  ap.opt("--reps", "3", "wiggles per setting");
  ap.opt("--out", "latency_raw.json", "raw data file");
  ap.opt("--rt", "80", "Linux real-time priority, 0 = off");
  ap.opt("--analyse", "", "FILE: no robot, just re-analyse a saved raw data file");
  ap.parse(argc, argv);
  install_sigint();
  if (ap.given("--analyse")) {
    try {
      print_table(read_json(ap.str("--analyse")));
    } catch (const std::exception& e) {
      fprintf(stderr, "%s\n", e.what());
      return 1;
    }
    return 0;
  }

  std::vector<std::pair<double, double>> configs;
  {
    std::string s = ap.str("--configs");
    size_t pos = 0;
    while (pos <= s.size()) {
      size_t comma = s.find(',', pos);
      std::string c = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
      size_t colon = c.find(':');
      if (colon == std::string::npos) {
        fprintf(stderr, "--configs: expected cmdT:gain, got '%s'\n", c.c_str());
        return 2;
      }
      configs.emplace_back(atof(c.substr(0, colon).c_str()), atof(c.substr(colon + 1).c_str()));
      if (comma == std::string::npos) break;
      pos = comma + 1;
    }
  }
  const int joint_no = (int)ap.integer("--joint"), joint = joint_no - 1;
  if (joint < 0 || joint > 5) {
    fprintf(stderr, "--joint must be 1..6\n");
    return 2;
  }
  const double amp = ap.num("--amp"), tm = ap.num("--tm");
  const int reps = (int)ap.integer("--reps");
  setup_realtime((int)ap.integer("--rt"));

  std::unique_ptr<FTSensor> ft;
  std::unique_ptr<Robot> robot;
  std::unique_ptr<FTThread> ftt;
  std::vector<Result> results;
  bool started = false, interrupted = false;
  try {
    ft = std::make_unique<FTSensor>(ap.str("--port"));
    robot = std::make_unique<Robot>();
    int err = robot->connect(ap.str("--ip"));
    if (err) {
      robot.reset();
      throw Fatal(fmt("cannot connect to the robot at %s (SDK error %d)", ap.str("--ip").c_str(), err));
    }
    sleep_s(0.5);
    Vec6 q = stable_q(*robot);
    Mat4 T = fk(q);
    double r_xy = std::hypot(T(0, 3), T(1, 3));
    printf("start q: %s\n", vstr(q, 2).c_str());
    printf("flange is %.0f mm from the J1 axis -> tool moves about %.0f mm sideways per wiggle\n", r_xy,
           r_xy * rad(amp));
    if (joint_no == 1 && r_xy < 250)
      printf("  (close to the J1 axis: weak signal. Reach further out if results look noisy)\n");
    int e1 = robot->enable(1), e2 = robot->mode(0);
    printf("RobotEnable/Mode(0): %d %d\n", e1, e2);
    sleep_s(0.5);
    ftt = std::make_unique<FTThread>(*ft);
    ftt->start();
    started = true;
    err = robot->servo_start();
    if (err) throw Fatal(fmt("ServoMoveStart error %d", err));
    for (auto [cmdT, gain] : configs) {
      std::string name = fmt("cmdT %.0f ms, gain %g", cmdT * 1000, gain);
      printf("\n%s: hands off, robot wiggles J%d ...\n", name.c_str(), joint_no);
      Result res = run_config(*robot, *ftt, joint, cmdT, gain, amp, tm, reps);
      res.name = name;
      results.push_back(res);
      if (res.error) {
        printf("  ServoJ refused this setting (error %d) -> skipped\n", res.error);
        continue;
      }
      sleep_s(0.3);
    }
  } catch (const Interrupted&) {
    interrupted = true;
  } catch (const Fatal& e) {
    printf("%s\n", e.what());
    interrupted = true;
  }
  if (robot && started) printf("ServoMoveEnd -> %d\n", robot->servo_end());
  if (ftt) ftt->stop();
  if (robot) robot->close();
  if (ft) ft->close();
  if (interrupted) return 1;

  write_json(ap.str("--out"), results);
  printf("\nraw data saved: %s\n\n", ap.str("--out").c_str());
  print_table(results);
  return 0;
}

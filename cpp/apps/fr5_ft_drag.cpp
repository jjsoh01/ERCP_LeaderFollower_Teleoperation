// FR5 hand-guiding with a wrist F/T sensor (AL.Robot FTR-300), v3: full 6-DoF.
// C++ port of fr5_ft_drag.py. Forces move the grip point, torques rotate the tool about it.
//
//   FTR-300 -> bias -> gravity-change correction -> wrench moved to the grip point
//   -> deadband -> admittance (translation + rotation) -> target pose -> own IK -> ServoJ
//
// Rotation centre = grip point (GRIP_MM). Pushing at the grip then gives pure translation and
// twisting it gives pure rotation, so the two do not leak into each other.
//
// Steps (E-stop in hand), run from the folder with the .json files:
//   fr5_ft_drag --calib-axes          # robot shows tool +X/+Y, you push the same way
//   fr5_ft_drag --no-rot              # translation only: check the directions
//   fr5_ft_drag --dry                 # no motion: check F/T signs and grip offset
//   fr5_ft_drag --ident               # J5 +-20, J6 +-60 deg: learn tool-side mass/COM
//   fr5_ft_drag --rot-axes z          # rotation about tool z only (= J6)
//   fr5_ft_drag --no-trans            # rotation only (all three axes)
//   fr5_ft_drag                       # full 6-DoF
//
// One-time setup: sudo bash setup_ubuntu.sh. The loop runs with real-time priority
// (SCHED_FIFO 80, --rt 0 = off) when allowed; best on the PREEMPT_RT kernel.
// Live tuning while it runs (keyboard, English input mode): h = help. Saved values go to
// ft_tune.json and are loaded automatically next time.
// UNTESTED on hardware.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <deque>
#include <memory>
#include <set>
#include <string>

#include "ft_sensor.hpp"
#include "kinematics.hpp"
#include "procedures.hpp"
#include "realtime.hpp"
#include "robot_io.hpp"
#include "tuner.hpp"
#include "ui_link.hpp"
#include "util.hpp"

namespace {
// ---- geometry: MEASURE THESE (tool frame = flange frame, mm) ------------
const Vec3 SENSOR_ORIGIN_MM(0.0, 0.0, 40.0);   // F/T measuring origin (FTR drawing + adapter)
const Vec3 GRIP_MM(0.0, 0.0, 120.0);           // centre of where your hand holds the handle
const SensorAxes AXES_DEFAULT{0.0, {1, 1, 1}, {1, 1, 1}};   // overridden by ft_axes.json

// ---- tuning (start conservative) ----------------------------------------
constexpr double RATE_HZ = 125.0;      // loop rate; ServoJ cmdT = 1/RATE_HZ
// translation of the grip point
constexpr double MASS = 5.3;           // [kg]
constexpr double DAMP = 85.0;          // [N·s/m]
constexpr double DEADBAND_N = 1.5;
// progressive: beyond KNEE (N, after the deadband) every extra newton counts BOOST times.
// Kept mild on purpose: the robot follows ~0.17 s late, and the steeper this slope, the more
// the hand + robot loop shakes (x3 shook at medium speed; x1.8 stays calm in simulation).
constexpr double J1_DIR_GAIN = 1.5;    // sideways around the base (the way J1 turns): lighter
constexpr double TRANS_KNEE_N = 4.0;   // = about 5.5 N of push (≈ 40 mm/s)
constexpr double TRANS_BOOST = 1.8;
constexpr double TRANS_LP_S = 0.5;     // translation anti-wobble damps only v minus its 0.5 s avg
constexpr double TRANS_WOB_MIN = 0.01; // [m/s] ripple smaller than this is ignored
constexpr double TRANS_WOB_MAX = 20.0; // max damping multiplier on the ripple
constexpr double TRANS_WOB_STEP = 3.0; // multiplier per detected ripple half-cycle
constexpr double V_MAX = 0.25;         // [m/s]
constexpr double A_MAX = 3.0;          // [m/s^2]
// rotation about the grip point:  tool x, tool y, tool z (= J6)
const Vec3 ROT_INERTIA(0.08, 0.08, 0.009);   // [kg·m^2]
const Vec3 ROT_DAMP(2.0, 2.0, 0.157);        // [N·m·s/rad]
const Vec3 TAU_DEADBAND(0.15, 0.15, 0.06);   // [N·m]  Tz noise is ~0.002
const Vec3 W_MAX_DEG(45.0, 45.0, 90.0);      // [deg/s]
// anti-wobble: the robot follows ServoJ ~0.17 s late. With a firm grip and light damping the
// hand + robot loop oscillates (~1-2 Hz). When an axis' commanded angular velocity reverses
// twice within OSC_HALF_MAX_S, its damping is multiplied by OSC_STEP (up to OSC_BOOST_MAX)
// and then relaxes back with time constant OSC_RELAX_S. Smooth turning is not affected.
constexpr double OSC_W_MIN_DEG = 3.0;  // [deg/s] smaller velocities are ignored
constexpr double OSC_HALF_MAX_S = 0.6; // reversals closer than this count as wobble
constexpr double OSC_STEP = 3.0;
constexpr double OSC_BOOST_MAX = 10.0;
constexpr double OSC_RELAX_S = 2.5;
// command-line multipliers on top of these (G = G times faster for the same push/twist):
//   --gain G      translation (divides MASS and DAMP)
//   --rot-gain G  rotation, all three axes (divides ROT_INERTIA and ROT_DAMP)
//   --z-gain G    tool z (J6) only, on top of --rot-gain
// safety
constexpr double F_STOP = 60.0;        // [N]
constexpr double TAU_STOP = 6.0;       // [N·m]
constexpr double QD_MAX_DEG = 120.0;   // [deg/s] joint speed cap: faster steps are scaled down
constexpr double TRACK_SLOW_DEG = 2.0; // robot off the commanded path by more -> slow down
constexpr double DELAY_SLOW_S = 0.20;  // robot following later than this -> drain the ServoJ queue
constexpr double DELAY_DRAINED_S = 0.12;   // ... until it is back under this
constexpr double TRACK_STOP_DEG = 8.0; // actual vs closest recent command -> stop (3 in a row)
constexpr double LAG_WINDOW_S = 1.0;   // how far back commands are compared
constexpr double RADIUS_MM = 0.0;      // default for --radius, 0 = off (was 500)
constexpr double TILT_LIMIT_DEG = 0.0;     // tool z axis may tilt this far from its start, 0 = off (was 120)
constexpr double JOINT_MARGIN_DEG = 5.0;   // every joint stops this far inside the soft limits
constexpr double JUMP_DEG = 5.0;       // one IK step moving a joint more = IK jump -> refused
constexpr double SING_DEG = 10.0;      // keep |q5| and |q3| (mod 180) at least this far from 0
constexpr int MISS_LIMIT = 3;

// ---- anti-wobble -----------------------------------------------------------
// Per-axis damping multiplier that rises when the velocity keeps reversing.
class AntiWobble {
 public:
  AntiWobble(double w_min = rad(OSC_W_MIN_DEG), double b_max = OSC_BOOST_MAX, double step = OSC_STEP)
      : w_min_(w_min), b_max_(b_max), step_(step) {}
  const Vec3& update(const Vec3& w, double dt) {
    t_ += dt;
    for (int i = 0; i < 3; ++i) {
      boost_[i] = 1.0 + (boost_[i] - 1.0) * std::exp(-dt / OSC_RELAX_S);
      double aw = std::abs(w[i]);
      peak_[i] = std::max(peak_[i], aw);
      double s = aw > w_min_ ? sgn(w[i]) : 0.0;
      bool flip = s != 0 && s != sign_[i];
      bool wobble = flip && sign_[i] != 0 && (t_ - t_last_[i] < OSC_HALF_MAX_S) && peak_[i] > 2 * w_min_;
      if (wobble) boost_[i] = std::min(boost_[i] * step_, b_max_);
      if (flip) {
        sign_[i] = s;
        t_last_[i] = t_;
        peak_[i] = aw;
      }
    }
    return boost_;
  }
 private:
  double w_min_, b_max_, step_;
  Vec3 sign_ = Vec3::Zero(), peak_ = Vec3::Zero(), t_last_ = Vec3::Constant(-9.0), boost_ = Vec3::Ones();
  double t_ = 0.0;
};

AntiWobble make_wob_v() { return AntiWobble(TRANS_WOB_MIN, TRANS_WOB_MAX, TRANS_WOB_STEP); }

// Soft limits of all joints from the controller, minus JOINT_MARGIN_DEG.
// (ServoJ past a soft limit = controller error 29 and the run stops.)
void joint_limits(Robot& robot, Vec6& lo, Vec6& hi) {
  double neg[6], pos[6];
  int err = robot.soft_limits(neg, pos);
  if (err == 0) {
    bool ok = true;
    for (int i = 0; i < 6; ++i) {
      lo[i] = std::min(neg[i], pos[i]) + JOINT_MARGIN_DEG;
      hi[i] = std::max(neg[i], pos[i]) - JOINT_MARGIN_DEG;
      ok = ok && hi[i] - lo[i] > 10.0;
    }
    if (ok) return;
  }
  printf("GetJointSoftLimitDeg returned %d %s %s\n", err, vec_str(neg, 6, 1).c_str(), vec_str(pos, 6, 1).c_str());
  printf("joint soft limits unknown -> only J6 limited to +-170 deg\n");
  lo.setConstant(-INFINITY);
  hi.setConstant(INFINITY);
  lo[5] = -170.0;
  hi[5] = 170.0;
}

Vec6 lim_excess(const Vec6& q, const Vec6& lo, const Vec6& hi) {
  return (lo - q).cwiseMax(0.0) + (q - hi).cwiseMax(0.0);
}
}  // namespace

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  Args ap("fr5_ft_drag", "FR5 hand-guiding with a wrist F/T sensor (6-DoF admittance)");
  ap.opt("--ip", "192.168.58.2", "robot controller IP");
  ap.opt("--port", "", "sensor serial port, e.g. /dev/ttyUSB0; auto if omitted");
  ap.flag("--dry", "sensor only, no robot");
  ap.flag("--ident", "learn tool-side mass/COM, then exit");
  ap.flag("--calib-axes", "find the sensor X/Y orientation by pushing along shown directions");
  ap.flag("--no-trans", "rotation only");
  ap.flag("--no-rot", "translation only");
  ap.opt("--rot-axes", "xyz", "tool axes allowed to rotate, e.g. z or xy");
  ap.opt("--radius", "", fmt("workspace sphere around the start grip point [mm], 0 = off (default %.0f)", RADIUS_MM));
  ap.opt("--gain", "1.0", "translation sensitivity multiplier, e.g. 0.7 or 1.5");
  ap.opt("--rot-gain", "1.0", "rotation sensitivity multiplier (x, y, z), e.g. 0.7 or 1.5");
  ap.flag("--no-antiwobble", "fixed damping (old behaviour)");
  ap.opt("--rt", "80", "Linux real-time priority 1-95, 0 = off");
  ap.opt("--cpu", "-1", "pin to this CPU core (-1 = no pin)");
  ap.opt("--log", "", "write a CSV per cycle, e.g. --log j6.csv");
  ap.opt("--z-gain", "1.0", "J6 (tool z) rotation sensitivity multiplier, e.g. 1.5 or 2");
  ap.opt("--follower", "", "teleop: follower FR5 IP (e.g. 192.168.58.3); it gets the same joint commands");
  ap.opt("--follow-align", "100", "teleop: largest joint difference [deg] the follower closes by itself at start");
  ap.opt("--follow-speed", "10", "teleop: follower speed while closing that difference [deg/s]");
  ap.parse(argc, argv);
  install_sigint();

  const double dt = 1.0 / RATE_HZ;
  const bool dry = ap.on("--dry");
  bool no_trans = ap.on("--no-trans"), no_rot = ap.on("--no-rot");   // web UI can change them live

  std::unique_ptr<FTSensor> ft;
  std::unique_ptr<Robot> robot;
  std::unique_ptr<Robot> fol;   // teleop follower: copies the leader's joint commands
  FILE* log = nullptr;
  int rc = 0;
  auto cleanup = [&]() {
    if (robot) {
      robot->servo_end();
      robot->close();
    }
    if (fol) {
      fol->servo_end();
      fol->close();
    }
    if (ft) ft->close();
    if (log) {
      fclose(log);
      printf("log saved: %s\n", ap.str("--log").c_str());
    }
    printf("stopped\n");
  };

  try {
    SensorAxes axes = load_axes(AXES_DEFAULT, ap.on("--calib-axes"));
    const Mat3 R_ts = axes.R_ts();   // sensor -> tool
    const double det_ts = R_ts.determinant();
    const Vec3 torque_sign(axes.torque_sign[0], axes.torque_sign[1], axes.torque_sign[2]);
    const Vec3 S = SENSOR_ORIGIN_MM / 1000.0, G = GRIP_MM / 1000.0;
    Vec3 rot_mask;
    std::string rot_axes = ap.str("--rot-axes");
    auto set_mask = [&]() {
      for (int i = 0; i < 3; ++i) rot_mask[i] = (rot_axes.find("xyz"[i]) != std::string::npos && !no_rot) ? 1.0 : 0.0;
    };
    set_mask();

    // tunable values: file constants -> ft_tune.json (if saved) -> command-line multipliers
    Params P;
    P[P_TRANS_DAMP] = DAMP;              P[P_TRANS_DEADBAND] = DEADBAND_N;   P[P_TRANS_MASS] = MASS;
    P[P_J6_DAMP] = ROT_DAMP[2];          P[P_J6_DEADBAND] = TAU_DEADBAND[2]; P[P_J6_INERTIA] = ROT_INERTIA[2];
    P[P_TILT_DAMP] = ROT_DAMP[0];        P[P_TILT_DEADBAND] = TAU_DEADBAND[0]; P[P_TILT_INERTIA] = ROT_INERTIA[0];
    P[P_TRANS_KNEE] = TRANS_KNEE_N;      P[P_TRANS_BOOST] = TRANS_BOOST;     P[P_TRANS_J1_GAIN] = J1_DIR_GAIN;
    P[P_V_MAX] = V_MAX * 1000.0;      P[P_W_MAX_J6] = W_MAX_DEG[2];       P[P_W_MAX_TILT] = W_MAX_DEG[0];
    P[P_A_MAX] = A_MAX;                P[P_JOINT_SPEED_MAX] = QD_MAX_DEG;  P[P_RADIUS] = RADIUS_MM;
    std::string src = "file constants";
    if (file_exists(TUNE_FILE)) {
      Json saved = Json::load(TUNE_FILE);
      for (const auto& kv : saved.o) {
        int i = p_index(kv.first);
        if (i >= 0) P[i] = kv.second.num();
      }
      src = TUNE_FILE;
    }
    if (ap.given("--radius")) P[P_RADIUS] = ap.num("--radius");
    double tg = std::max(ap.num("--gain"), 0.1), rg = std::max(ap.num("--rot-gain"), 0.1),
           zg = std::max(ap.num("--z-gain"), 0.1);
    P[P_TRANS_DAMP] /= tg;
    P[P_TRANS_MASS] /= tg;
    P[P_TILT_DAMP] /= rg;
    P[P_TILT_INERTIA] /= rg;
    P[P_J6_DAMP] /= rg * zg;
    P[P_J6_INERTIA] /= rg * zg;
    printf("tuning from %s%s\n", src.c_str(),
           (tg != 1.0 || rg != 1.0 || zg != 1.0)
               ? fmt(", x%g move / x%g rot / x%g J6 from options", tg, rg, zg).c_str() : "");
    setup_realtime((int)ap.integer("--rt"), (int)ap.integer("--cpu"));
    ft = std::make_unique<FTSensor>(ap.str("--port"));

    if (!dry) {
      robot = std::make_unique<Robot>();
      int err = robot->connect(ap.str("--ip"));
      if (err) {
        robot.reset();
        throw Fatal(fmt("cannot connect to the robot at %s (error %d: -2 state port 20004, -4 XML-RPC 20003)\n"
                        "  -> check the cable / PC IP 192.168.58.x / controller power",
                        ap.str("--ip").c_str(), err));
      }
      sleep_s(0.5);
      int e1 = robot->enable(1), e2 = robot->mode(0);
      printf("RobotEnable/Mode(0): %d %d\n", e1, e2);
      sleep_s(0.5);
      err = robot->servo_start();
      if (err) throw Fatal(fmt("ServoMoveStart error %d", err));
    }

    if (ap.on("--calib-axes")) {
      if (!robot) throw Fatal("--calib-axes needs the robot");
      calib_axes(*robot, *ft, dt, AXES_DEFAULT.torque_sign).save(AXES_FILE);
      printf("saved %s (used automatically from now on; run --ident again)\n", AXES_FILE);
      cleanup();
      return 0;
    }
    if (ap.on("--ident")) {
      if (!robot) throw Fatal("--ident needs the robot");
      identify(*robot, *ft, R_ts, dt).save(GRAV_FILE);
      printf("saved %s\n", GRAV_FILE);
      cleanup();
      return 0;
    }

    Gravity grav = Gravity::load(GRAV_FILE);
    printf("gravity model: m = %.3f kg, c = %s mm%s\n", grav.m, vstr(grav.c * 1000.0, 1).c_str(),
           grav.m != 0.0 ? "" : "  (none: run --ident first)");
    std::string axes_on;
    for (int i = 0; i < 3; ++i)
      if (rot_mask[i] != 0) axes_on += "xyz"[i];
    printf("rotation axes: %s, translation: %s\n", axes_on.empty() ? "none" : axes_on.c_str(), no_trans ? "off" : "on");
    printf("bias: hands off ...\n");
    ft->set_bias(300);

    Mat3 R_t = Mat3::Identity(), R0 = Mat3::Identity();
    Vec6 q_cmd = Vec6::Zero(), q_lo, q_hi;
    Vec3 pG = Vec3::Zero(), pG0 = Vec3::Zero();
    std::unique_ptr<JointMonitor> mon;
    int over = 0;
    double delay_ms = 0.0, raw_lag = 0.0, spd = 1.0;   // spd: joint speed cap scale (robot behind -> <1)
    std::set<std::string> limits;                       // which limits acted (status line)
    std::set<std::string> ui_limits;                    // same, for the web UI (25 Hz)
    const size_t hist_len = (size_t)(LAG_WINDOW_S * RATE_HZ);
    std::deque<Vec6> hist;                              // recent joint commands
    if (robot) {
      q_cmd = stable_q(*robot);
      mon = std::make_unique<JointMonitor>(q_cmd);
      Mat4 T0 = fk(q_cmd);
      R_t = T0.block<3, 3>(0, 0);
      R0 = R_t;
      pG = T0.block<3, 1>(0, 3) + R_t * (G * 1000.0);   // grip point, base frame [mm]
      pG0 = pG;
      grav.set_ref(R_t * R_ts);
      printf("start q: %s\n", vstr(q_cmd, 2).c_str());
      joint_limits(*robot, q_lo, q_hi);
      std::string s;
      for (int i = 0; i < 6; ++i) s += fmt("%sJ%d %.0f..%.0f", i ? "  " : "", i + 1, q_lo[i], q_hi[i]);
      printf("joint range used (soft limits - %.0f deg): %s\n", JOINT_MARGIN_DEG, s.c_str());
      Vec6 ex = lim_excess(q_cmd, q_lo, q_hi);
      for (int i = 0; i < 6; ++i)
        if (ex[i] > 0)
          printf("WARNING: J%d = %.1f deg is at its soft limit: it can only move back toward the middle "
                 "(better: move it away first, then restart)\n", i + 1, q_cmd[i]);
    }
    std::unique_ptr<JointMonitor> mon_f;
    if (robot && !ap.str("--follower").empty()) {
      const std::string fip = ap.str("--follower");
      if (fip == ap.str("--ip")) throw Fatal("--follower is the same IP as the leader (--ip)");
      fol = std::make_unique<Robot>();
      fol->ui_src = "follower";
      if (int err = fol->connect(fip)) {
        fol.reset();
        throw Fatal(fmt("cannot connect to the follower at %s (error %d: -2 state port 20004, -4 XML-RPC 20003)",
                        fip.c_str(), err));
      }
      sleep_s(0.5);
      printf("follower %s RobotEnable/Mode(0): %d %d\n", fip.c_str(), fol->enable(1), fol->mode(0));
      sleep_s(0.5);
      if (int err = fol->servo_start()) throw Fatal(fmt("follower ServoMoveStart error %d", err));
      const Vec6 qf = stable_q(*fol);
      printf("follower start q: %s\n", vstr(qf, 2).c_str());
      Vec6 flo, fhi;
      joint_limits(*fol, flo, fhi);   // both arms must stay inside their own limits
      q_lo = q_lo.cwiseMax(flo);
      q_hi = q_hi.cwiseMin(fhi);
      const Vec6 diff = q_cmd - qf;
      const double dmax = diff.cwiseAbs().maxCoeff();
      const double align_max = ap.num("--follow-align");
      if (dmax > align_max) {
        std::string s;
        for (int i = 0; i < 6; ++i) s += fmt("%sJ%d %+.1f", i ? "  " : "", i + 1, diff[i]);
        throw Fatal(fmt("follower is %.1f deg away from the leader pose (%s; allowed %.0f, --follow-align)\n"
                        "  -> jog the follower close to the leader pose first (or raise --follow-align, "
                        "it moves in a straight joint line: check nothing is in the way)",
                        dmax, s.c_str(), align_max));
      }
      for (int i = 0; i < 6; ++i)
        if (q_cmd[i] < q_lo[i] || q_cmd[i] > q_hi[i])
          printf("WARNING: J%d = %.1f deg is outside the follower's range %.0f..%.0f\n", i + 1, q_cmd[i], q_lo[i],
                 q_hi[i]);
      if (dmax > 0.05) {
        const double sp = std::clamp(ap.num("--follow-speed"), 1.0, 30.0);
        printf("follower: moving to the leader pose (%.1f deg at %.0f deg/s, %.1f s) ...\n", dmax, sp, dmax / sp);
        try {
          ramp_to(*fol, qf, q_cmd, dt, sp);
        } catch (const std::runtime_error& e) {
          throw Fatal(fmt("follower: %s while moving to the leader pose", e.what()));
        }
        sleep_s(0.3);
      }
      mon_f = std::make_unique<JointMonitor>(q_cmd);
      printf("teleop: follower %s follows every joint command\n", fip.c_str());
    }

    Vec3 v = Vec3::Zero(), w = Vec3::Zero();           // v: base [m/s], w: tool [rad/s]
    Tuner tuner(P, TUNE_FILE);
    if (ui::active())
      ui::send(fmt("{\"type\": \"drag_info\", \"grip_mm\": [%.1f, %.1f, %.1f], \"sensor_mm\": [%.1f, %.1f, %.1f], "
                   "\"dry\": %s, \"schema\": %s}",
                   GRIP_MM[0], GRIP_MM[1], GRIP_MM[2], SENSOR_ORIGIN_MM[0], SENSOR_ORIGIN_MM[1], SENSOR_ORIGIN_MM[2],
                   dry ? "true" : "false", Tuner::schema_json().c_str()));
    tuner.print_all();
    printf("%s\n", TUNE_HELP);
    bool wobble_on = !ap.on("--no-antiwobble");
    AntiWobble wob, wob_v = make_wob_v();
    Vec3 boost = Vec3::Ones(), boost_v = Vec3::Ones();
    Vec3 v_lp = Vec3::Zero();                           // slow average of v (base frame)
    auto set_wobble = [&](bool on) {
      wobble_on = on;
      boost.setOnes();
      boost_v.setOnes();
      wob = AntiWobble();
      wob_v = make_wob_v();
      printf("==== anti-wobble %s\n", wobble_on ? "on" : "off");
    };
    // current values of the options the web UI can change while running
    auto send_opts = [&]() {
      if (!ui::active()) return;
      ui::send(fmt("{\"type\": \"opts\", \"values\": {\"--no-trans\": %s, \"--no-rot\": %s, \"--rot-axes\": %s, "
                   "\"--gain\": \"%g\", \"--rot-gain\": \"%g\", \"--z-gain\": \"%g\", \"--no-antiwobble\": %s, "
                   "\"--radius\": \"%g\"}}",
                   no_trans ? "true" : "false", no_rot ? "true" : "false", json_str(rot_axes).c_str(), tg, rg, zg,
                   wobble_on ? "false" : "true", P[P_RADIUS]));
    };
    // web UI option change while running; false = not a live option (or a bad value)
    auto apply_opt = [&](const std::string& name, const std::string& val) -> bool {
      const bool on = val == "1";
      char* end = nullptr;
      const double x = strtod(val.c_str(), &end);
      const bool num_ok = !val.empty() && end && *end == 0 && std::isfinite(x);
      if (name == "--no-trans") {
        no_trans = on;
        v.setZero();
        v_lp.setZero();
        boost_v.setOnes();
      } else if (name == "--no-rot" || name == "--rot-axes") {
        if (name == "--no-rot") no_rot = on;
        else {
          std::string a;
          for (char c : std::string("xyz")) if (val.find(c) != std::string::npos) a += c;
          rot_axes = a;
        }
        set_mask();
        for (int i = 0; i < 3; ++i) if (rot_mask[i] == 0) w[i] = 0.0;
      } else if (name == "--no-antiwobble") {
        if (wobble_on == on) set_wobble(!on);
      } else if (name == "--radius") {
        if (!num_ok) return false;
        tuner.set("radius", x);
      } else if (name == "--gain" || name == "--rot-gain" || name == "--z-gain") {
        if (!num_ok) return false;
        const double g = std::clamp(x, 0.1, 10.0);
        if (name == "--gain") {
          P[P_TRANS_DAMP] *= tg / g;
          P[P_TRANS_MASS] *= tg / g;
          tg = g;
        } else if (name == "--rot-gain") {
          P[P_TILT_DAMP] *= rg / g;
          P[P_TILT_INERTIA] *= rg / g;
          P[P_J6_DAMP] *= rg / g;
          P[P_J6_INERTIA] *= rg / g;
          rg = g;
        } else {
          P[P_J6_DAMP] *= zg / g;
          P[P_J6_INERTIA] *= zg / g;
          zg = g;
        }
      } else {
        return false;
      }
      std::string axes;
      for (int i = 0; i < 3; ++i) if (rot_mask[i] != 0) axes += "xyz"[i];
      printf("==== %s -> rotation axes: %s, translation: %s, gains x%g move / x%g rot / x%g J6\n",
             name.c_str(), axes.empty() ? "none" : axes.c_str(), no_trans ? "off" : "on", tg, rg, zg);
      return true;
    };
    send_opts();
    Mat3 M_j1 = Mat3::Identity();                       // base -> (J1 dir, radial, vertical)
    if (!ap.str("--log").empty()) {
      log = fopen(ap.str("--log").c_str(), "w");
      if (!log) throw Fatal("cannot write " + ap.str("--log"));
      fprintf(log, "t,Tx,Ty,Tz,wx,wy,wz,boost_z,q6_cmd,q6_act\n");
    }
    bool have_q_act = false;
    Vec6 q_act = Vec6::Zero();
    const double t_start = now();
    int miss = 0;
    long n = 0;
    double t_next = now(), worst = 0.0, lag = 0.0;
    bool draining = false;   // robot follows too late -> send a bit slower until it catches up
    double lag_f = 0.0, delay_f = 0.0;   // follower: tracking error [deg], delay [ms]
    int over_f = 0;
    const int status_every = (int)(RATE_HZ / 5);

    while (!g_stop) {
      const double t0 = now();
      auto acts = tuner.poll();
      if (acts.count("quit")) break;
      if (acts.count("wobble")) {
        set_wobble(!wobble_on);
        send_opts();
      }
      if (!tuner.opts.empty()) {
        bool any = false;
        for (const auto& [name, val] : tuner.opts) any |= apply_opt(name, val);
        tuner.opts.clear();
        if (any) ui::send(tuner.values_json());
        send_opts();
      }
      if (acts.count("bias")) {
        printf("==== re-zero: hands off ...\n");
        v.setZero();
        w.setZero();
        v_lp.setZero();
        ft->set_bias(300);
        grav.set_ref(R_t * R_ts);
        printf("==== re-zero done\n");
        t_next = now();
        continue;
      }
      const Vec3 rot_damp(P[P_TILT_DAMP], P[P_TILT_DAMP], P[P_J6_DAMP]);
      const Vec3 rot_inertia(P[P_TILT_INERTIA], P[P_TILT_INERTIA], P[P_J6_INERTIA]);
      const Vec3 tau_dbv(P[P_TILT_DEADBAND], P[P_TILT_DEADBAND], P[P_J6_DEADBAND]);
      const Vec3 w_max(rad(P[P_W_MAX_TILT]), rad(P[P_W_MAX_TILT]), rad(P[P_W_MAX_J6]));

      Wrench wr{};
      auto d = ft->read_ft();
      if (!d) {
        if (++miss >= MISS_LIMIT) {
          printf("sensor timeout -> stop\n");
          break;
        }
      } else {
        miss = 0;
        if (d->fail) {
          printf("sensor status FAIL -> stop\n");
          break;
        }
        wr = grav.correct(d->ft, R_t * R_ts);
      }
      const Vec3 f_tool = R_ts * wv3(wr, 0);
      const Vec3 tau_s = torque_sign.cwiseProduct(det_ts * (R_ts * wv3(wr, 3)));   // about sensor origin
      const Vec3 tau_g = tau_s + (S - G).cross(f_tool);                         // about grip point
      if (f_tool.norm() > F_STOP || tau_g.norm() > TAU_STOP) {
        printf("|F|=%.1f N, |T|=%.2f N·m over limit -> stop\n", f_tool.norm(), tau_g.norm());
        break;
      }

      if (!no_trans) {                                   // implicit: stable for any mass/damp
        const double m_ = P[P_TRANS_MASS], d_ = P[P_TRANS_DAMP];
        Vec3 f_db = deadband(f_tool, P[P_TRANS_DEADBAND]);
        double fn = f_db.norm();
        if (fn > P[P_TRANS_KNEE])                          // progressive: firm push -> faster
          f_db *= (P[P_TRANS_KNEE] + P[P_TRANS_BOOST] * (fn - P[P_TRANS_KNEE])) / fn;
        // anti-wobble on the speed ripple only (v - its slow average): shaking, even while
        // moving fast in one direction, gets damped; steady speed is untouched
        v_lp += (v - v_lp) * (dt / TRANS_LP_S);
        // work in (J1 direction, radial, vertical): the J1 direction gets its own gain
        if (robot) M_j1 = j1_frame(pG, &M_j1);
        const Vec3 g_dir(P[P_TRANS_J1_GAIN], 1.0, 1.0);
        const Vec3 m_l = Vec3::Constant(m_).cwiseQuotient(g_dir), d_l = Vec3::Constant(d_).cwiseQuotient(g_dir);
        const Vec3 f_l = M_j1 * (R_t * f_db), vlp_l = M_j1 * v_lp;
        Vec3 v_l = M_j1 * v;
        if (wobble_on) boost_v = wob_v.update(v_l - vlp_l, dt);
        for (int i = 0; i < 3; ++i)
          v_l[i] = (v_l[i] + dt * (f_l[i] + (boost_v[i] - 1.0) * d_l[i] * vlp_l[i]) / m_l[i]) /
                   (1.0 + dt * d_l[i] * boost_v[i] / m_l[i]);
        const Vec3 v_new = M_j1.transpose() * v_l;
        Vec3 acc = (v_new - v) / dt;
        double an = acc.norm();
        if (an > P[P_A_MAX]) acc *= P[P_A_MAX] / an;
        v += acc * dt;
        double vn = v.norm(), v_cap = P[P_V_MAX] / 1000.0;
        if (vn > v_cap) v *= v_cap / vn;
      }
      Vec3 tau_db;
      for (int i = 0; i < 3; ++i) tau_db[i] = sgn(tau_g[i]) * std::max(std::abs(tau_g[i]) - tau_dbv[i], 0.0);
      if (wobble_on) boost = wob.update(w, dt);
      const Vec3 d_eff = rot_damp.cwiseProduct(boost);
      for (int i = 0; i < 3; ++i) {
        w[i] = (w[i] + dt * rot_mask[i] * tau_db[i] / rot_inertia[i]) / (1.0 + dt * d_eff[i] / rot_inertia[i]);
        w[i] = std::clamp(w[i] * rot_mask[i], -w_max[i], w_max[i]);
      }

      if (robot) {
        Vec3 pG_new = pG + v * dt * 1000.0;
        const double radius = P[P_RADIUS];
        if (radius > 0 && (pG_new - pG0).norm() > radius) {   // at the sphere: slide along it
          double r_old = (pG - pG0).norm();
          Vec3 nr = (pG - pG0) / std::max(r_old, 1e-9);
          v -= std::max(v.dot(nr), 0.0) * nr;                  // drop only the outward part
          pG_new = pG + v * dt * 1000.0;
          double r_cap = std::max(r_old, radius);              // never jumps, never grows
          Vec3 off = pG_new - pG0;
          if (off.norm() > r_cap) pG_new = pG0 + off * (r_cap / off.norm());
          limits.insert("radius");
        }
        Mat3 R_new = R_t * exp_so3(w * dt);                    // rotate about tool axes
        if (TILT_LIMIT_DEG > 0 &&
            deg(std::acos(std::clamp(R_new.col(2).dot(R0.col(2)), -1.0, 1.0))) > TILT_LIMIT_DEG) {
          R_new = R_t;
          w.setZero();
          limits.insert("tilt");
        }
        Vec3 p_fl = pG_new - R_new * (G * 1000.0);             // flange target keeps grip fixed
        Vec6 q_new = ik_step(q_cmd, p_fl, R_new);
        Vec6 dq = q_new - q_cmd;
        const bool jump = (dq.cwiseAbs().array() > JUMP_DEG).any();
        const double ratio = dq.cwiseAbs().maxCoeff() / (P[P_JOINT_SPEED_MAX] * spd * dt);
        if (ratio > 1.0 && !jump) {                            // too fast for the robot
          q_new = q_cmd + dq / ratio;
          Mat4 T_new = fk(q_new);
          R_new = T_new.block<3, 3>(0, 0);
          pG_new = T_new.block<3, 1>(0, 3) + R_new * (G * 1000.0);
          v /= ratio;
          w /= ratio;
          limits.insert("joint speed");
        }
        const double m_new = sing_margin(q_new), m_old = sing_margin(q_cmd);
        bool too_close = m_new < std::sin(rad(SING_DEG)) && m_new < m_old;
        if (too_close && !jump) {                              // try sliding along it
          Vec6 q_try = q_cmd + sing_slide(q_cmd, q_new - q_cmd);
          if (sing_margin(q_try) >= m_old - 1e-5 && (q_try - q_cmd).cwiseAbs().maxCoeff() > 1e-4) {
            q_new = q_try;
            too_close = false;
            Mat4 T_new = fk(q_new);
            R_new = T_new.block<3, 3>(0, 0);
            pG_new = T_new.block<3, 1>(0, 3) + R_new * (G * 1000.0);
            limits.insert("singular " + sing_name(q_cmd) + ", sliding");
          }
        }
        const Vec6 ex_new = lim_excess(q_new, q_lo, q_hi), ex_old = lim_excess(q_cmd, q_lo, q_hi);
        std::string past;                                      // joints moving toward a limit
        for (int i = 0; i < 6; ++i)
          if (ex_new[i] > ex_old[i] + 1e-9) past += (past.empty() ? "J" : ",J") + std::to_string(i + 1);
        if (jump || too_close || !past.empty()) {
          v.setZero();                                         // refuse this step, hold
          w.setZero();
          q_new = q_cmd;
          if (too_close) limits.insert("singular " + sing_name(q_cmd));
          if (!past.empty()) limits.insert("soft limit " + past);
          if (jump) limits.insert("IK jump");
        } else {
          pG = pG_new;
          R_t = R_new;
        }
        hist.push_back(q_new);
        if (hist.size() > hist_len) hist.pop_front();
        have_q_act = mon->read(*robot, q_act);
        if (!have_q_act) {                                     // glitched state frame: skip check
          if (mon->bad > 25) {                                 // 0.2 s without a valid reading
            printf("robot state stream lost -> stop\n");
            break;
          }
        } else {
          // the robot follows ServoJ with some delay: compare with the closest recent
          // command, so only a real stall/block trips the check
          std::vector<double> errs(hist.size());
          for (size_t k = 0; k < hist.size(); ++k) errs[k] = (hist[k] - q_act).cwiseAbs().maxCoeff();
          lag = *std::min_element(errs.begin(), errs.end());
          size_t k = 0;
          for (size_t j = 0; j < errs.size(); ++j)
            if (errs[j] <= lag + 0.05) k = j;                  // most recent match
          delay_ms = double(hist.size() - 1 - k) * dt * 1000.0;
          raw_lag = errs.back();
          // follower: same check against the same command history
          if (fol) {
            Vec6 qf;
            if (!mon_f->read(*fol, qf)) {
              if (mon_f->bad > 25) {
                printf("follower state stream lost -> stop\n");
                break;
              }
            } else {
              std::vector<double> ef(hist.size());
              for (size_t k2 = 0; k2 < hist.size(); ++k2) ef[k2] = (hist[k2] - qf).cwiseAbs().maxCoeff();
              lag_f = *std::min_element(ef.begin(), ef.end());
              size_t kf = 0;
              for (size_t j = 0; j < ef.size(); ++j)
                if (ef[j] <= lag_f + 0.05) kf = j;
              delay_f = double(hist.size() - 1 - kf) * dt * 1000.0;
              over_f = lag_f > TRACK_STOP_DEG ? over_f + 1 : 0;
              if (over_f >= 3) {
                printf("follower tracking error %.1f deg -> stop\n", lag_f);
                printf("  cmd: %s\n", vstr(q_new, 2).c_str());
                printf("  act: %s\n", vstr(qf, 2).c_str());
                break;
              }
              if (lag_f > TRACK_SLOW_DEG) limits.insert("follower behind");
            }
          }
          // delay: the controller's ServoJ queue has grown -> drain it (sending slower)
          // instead of lowering the speed cap, which would make the arm feel locked
          const double d_worst = std::max(delay_ms, fol ? delay_f : 0.0);
          if (d_worst > DELAY_SLOW_S * 1000.0) draining = true;
          else if (d_worst < DELAY_DRAINED_S * 1000.0) draining = false;
          if (draining) limits.insert("queue drain");
          if (lag > TRACK_SLOW_DEG) {
            spd = std::max(spd * 0.9, 0.1);                    // robot can't keep up: lower the cap
            limits.insert("robot behind");
          } else {
            spd = std::min(spd + 0.004, 1.0);                  // back to full in ~2 s
          }
          over = lag > TRACK_STOP_DEG ? over + 1 : 0;
          if (over >= 3) {
            printf("joint tracking error %.1f deg (vs latest cmd %.1f) -> stop\n", lag, raw_lag);
            printf("  cmd: %s\n", vstr(q_new, 2).c_str());
            printf("  act: %s\n", vstr(q_act, 2).c_str());
            break;
          }
        }
        int err = robot->servo_j(q_new, dt);
        if (err) {
          printf("ServoJ error %d -> stop%s\n", err, err == 29 ? "  (29 = a joint target is past its soft limit)" : "");
          printf("  q: %s\n", vstr(q_new, 2).c_str());
          break;
        }
        if (fol) {
          int ef = fol->servo_j(q_new, dt);
          if (ef) {
            printf("follower ServoJ error %d -> stop%s\n", ef,
                   ef == 29 ? "  (29 = a joint target is past its soft limit)" : "");
            break;
          }
        }
        q_cmd = q_new;
        if (n % 50 == 0) R_t = orthonormalize(R_t);
      }

      const double busy = now() - t0;
      if (log) {
        double q6c = robot ? q_cmd[5] : NAN, q6a = have_q_act ? q_act[5] : NAN;
        fprintf(log, "%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f\n", t0 - t_start, tau_g[0], tau_g[1],
                tau_g[2], deg(w[0]), deg(w[1]), deg(w[2]), boost[2], q6c, q6a);
      }
      worst = std::max(worst, busy);
      if (ui::active()) ui_limits.insert(limits.begin(), limits.end());   // before the status line clears them
      ++n;
      if (n % status_every == 0 && !tuner.status) {
        limits.clear();
      } else if (n % status_every == 0) {
        std::string extra;
        if (robot) {
          extra = fmt(" | moved %5.1f mm rot %5.1f deg lag %4.2f deg (raw %4.2f, delay %3.0f ms)", (pG - pG0).norm(),
                      deg(rot_err(R_t, R0).norm()), lag, raw_lag, delay_ms);
          if (spd < 0.99) extra += fmt(" speed x%.2f", spd);
          if (fol) extra += fmt(" | follower lag %4.2f deg delay %3.0f ms", lag_f, delay_f);
          if (!limits.empty()) {
            extra += " | LIMIT: ";
            bool first = true;
            for (auto& l : limits) {
              extra += (first ? "" : ", ") + l;
              first = false;
            }
          }
          limits.clear();
        }
        printf("F[N] %6.1f %6.1f %6.1f  T_grip[N·m] %+5.2f %+5.2f %+5.2f | v %5.1f mm/s w %5.1f deg/s damp x%4.1f%s | "
               "%4.1f ms (worst %4.1f)\n",
               f_tool[0], f_tool[1], f_tool[2], tau_g[0], tau_g[1], tau_g[2], v.norm() * 1e3, deg(w.norm()),
               std::max(boost.maxCoeff(), boost_v.maxCoeff()), extra.c_str(), busy * 1e3, worst * 1e3);
        worst = 0.0;
      }

      if (n % 5 == 0 && ui::active()) {                // web UI: 25 Hz live values
        std::string lim;
        for (auto& l : ui_limits) lim += (lim.empty() ? "" : ", ") + json_str(l);
        ui_limits.clear();
        ui::send(fmt("{\"type\": \"drag\", \"F\": [%.2f, %.2f, %.2f], \"T\": [%.3f, %.3f, %.3f], \"v\": %.1f, "
                     "\"w\": %.1f, \"moved\": %.1f, \"rot\": %.1f, \"lag\": %.2f, \"delay\": %.0f, \"spd\": %.2f, "
                     "\"damp\": %.1f, \"ms\": %.2f, \"wobble\": %s, \"fol\": %s, \"limits\": [%s]}",
                     f_tool[0], f_tool[1], f_tool[2], tau_g[0], tau_g[1], tau_g[2], v.norm() * 1e3, deg(w.norm()),
                     robot ? (pG - pG0).norm() : 0.0, robot ? deg(rot_err(R_t, R0).norm()) : 0.0, lag, delay_ms, spd,
                     std::max(boost.maxCoeff(), boost_v.maxCoeff()), busy * 1e3, wobble_on ? "true" : "false",
                     fol ? fmt("{\"lag\": %.2f, \"delay\": %.0f}", lag_f, delay_f).c_str() : "null", lim.c_str()));
      }

      t_next += dt * (draining ? SERVO_DRAIN : SERVO_PACE);   // see SERVO_PACE in robot_io.hpp
      if (t_next - now() > 0) sleep_until(t_next);
      else t_next = now();
    }
  } catch (const Interrupted&) {
  } catch (const Fatal& e) {
    printf("%s\n", e.what());
    rc = 1;
  } catch (const std::exception& e) {
    printf("error: %s\n", e.what());
    rc = 1;
  }
  cleanup();
  return rc;
}

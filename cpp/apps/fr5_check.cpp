// FR5 hand-guiding with a wrist F/T sensor (AL.Robot FTR-300), v3: full 6-DoF.
// C++ port of fr5_check.py: the earlier, simpler loop (explicit Euler admittance, fixed
// tuning, hard workspace clamp, 1 deg max joint step). Same steps as fr5_ft_drag:
//   fr5_check --calib-axes | --no-rot | --dry | --ident | --rot-axes z | --no-trans | (none)
// UNTESTED on hardware.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>

#include "ft_sensor.hpp"
#include "kinematics.hpp"
#include "procedures.hpp"
#include "robot_io.hpp"
#include "util.hpp"

namespace {
// ---- geometry: MEASURE THESE (tool frame = flange frame, mm) ------------
const Vec3 SENSOR_ORIGIN_MM(0.0, 0.0, 40.0);
const Vec3 GRIP_MM(0.0, 0.0, 120.0);
const SensorAxes AXES_DEFAULT{0.0, {1, 1, 1}, {1, 1, 1}};

// ---- tuning (start conservative) ----------------------------------------
constexpr double RATE_HZ = 125.0;
constexpr double MASS = 8.0;           // [kg]
constexpr double DAMP = 150.0;         // [N·s/m]   10 N beyond deadband ≈ 0.067 m/s
constexpr double DEADBAND_N = 2.0;
constexpr double V_MAX = 0.10;         // [m/s]
constexpr double A_MAX = 1.0;          // [m/s^2]
const Vec3 ROT_INERTIA(0.08, 0.08, 0.04);   // [kg·m^2]
const Vec3 ROT_DAMP(2.0, 2.0, 0.7);         // [N·m·s/rad]
const Vec3 TAU_DEADBAND(0.15, 0.15, 0.06);  // [N·m]
const Vec3 W_MAX_DEG(45.0, 45.0, 90.0);     // [deg/s]
// safety
constexpr double F_STOP = 60.0;
constexpr double TAU_STOP = 6.0;
constexpr double TRACK_STOP_DEG = 5.0;
constexpr double LAG_WINDOW_S = 0.4;
constexpr double RADIUS_MM = 300.0;    // grip point stays within this distance of its start
constexpr double ROT_LIMIT_DEG = 120.0;// total orientation change from start
constexpr double JSTEP_MAX_DEG = 1.0;  // max joint change per cycle
constexpr double SING_DEG = 10.0;
constexpr int MISS_LIMIT = 3;
}  // namespace

int main(int argc, char** argv) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  Args ap("fr5_check", "FR5 hand-guiding, simple version (fixed tuning)");
  ap.opt("--ip", "192.168.58.2", "robot controller IP");
  ap.opt("--port", "", "sensor serial port; auto if omitted");
  ap.flag("--dry", "sensor only, no robot");
  ap.flag("--ident", "learn tool-side mass/COM, then exit");
  ap.flag("--calib-axes", "find the sensor X/Y orientation by pushing along shown directions");
  ap.flag("--no-trans", "rotation only");
  ap.flag("--no-rot", "translation only");
  ap.opt("--rot-axes", "xyz", "tool axes allowed to rotate, e.g. z or xy");
  ap.opt("--z-gain", "1.0", "J6 (tool z) rotation sensitivity multiplier, e.g. 1.5 or 2");
  ap.parse(argc, argv);
  install_sigint();

  const double dt = 1.0 / RATE_HZ;
  const bool no_trans = ap.on("--no-trans"), no_rot = ap.on("--no-rot");
  std::unique_ptr<FTSensor> ft;
  std::unique_ptr<Robot> robot;
  int rc = 0;
  auto cleanup = [&]() {
    if (robot) {
      robot->servo_end();
      robot->close();
    }
    if (ft) ft->close();
    printf("stopped\n");
  };

  try {
    SensorAxes axes = load_axes(AXES_DEFAULT, ap.on("--calib-axes"));
    const Mat3 R_ts = axes.R_ts();
    const double det_ts = R_ts.determinant();
    const Vec3 torque_sign(axes.torque_sign[0], axes.torque_sign[1], axes.torque_sign[2]);
    const Vec3 S = SENSOR_ORIGIN_MM / 1000.0, G = GRIP_MM / 1000.0;
    Vec3 rot_mask;
    const std::string rot_axes = ap.str("--rot-axes");
    for (int i = 0; i < 3; ++i) rot_mask[i] = (rot_axes.find("xyz"[i]) != std::string::npos && !no_rot) ? 1.0 : 0.0;
    const Vec3 zg(1.0, 1.0, std::max(ap.num("--z-gain"), 0.1));
    const Vec3 rot_damp = ROT_DAMP.cwiseQuotient(zg), rot_inertia = ROT_INERTIA.cwiseQuotient(zg);
    ft = std::make_unique<FTSensor>(ap.str("--port"));

    if (!ap.on("--dry")) {
      robot = std::make_unique<Robot>();
      int err = robot->connect(ap.str("--ip"));
      if (err) {
        robot.reset();
        throw Fatal(fmt("cannot connect to the robot at %s (SDK error %d)", ap.str("--ip").c_str(), err));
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
    Vec6 q_cmd = Vec6::Zero();
    Vec3 pG = Vec3::Zero(), pG0 = Vec3::Zero();
    std::unique_ptr<JointMonitor> mon;
    int over = 0;
    double delay_ms = 0.0, raw_lag = 0.0;
    const size_t hist_len = (size_t)(LAG_WINDOW_S * RATE_HZ);
    std::deque<Vec6> hist;
    if (robot) {
      q_cmd = stable_q(*robot);
      mon = std::make_unique<JointMonitor>(q_cmd);
      Mat4 T0 = fk(q_cmd);
      R_t = T0.block<3, 3>(0, 0);
      R0 = R_t;
      pG = T0.block<3, 1>(0, 3) + R_t * (G * 1000.0);
      pG0 = pG;
      grav.set_ref(R_t * R_ts);
      printf("start q: %s\n", vstr(q_cmd, 2).c_str());
    }

    Vec3 v = Vec3::Zero(), w = Vec3::Zero();
    int miss = 0;
    long n = 0;
    double t_next = now(), worst = 0.0, lag = 0.0;
    const Vec3 w_max = W_MAX_DEG * (M_PI / 180.0);
    while (!g_stop) {
      const double t0 = now();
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
      const Vec3 tau_s = torque_sign.cwiseProduct(det_ts * (R_ts * wv3(wr, 3)));
      const Vec3 tau_g = tau_s + (S - G).cross(f_tool);
      if (f_tool.norm() > F_STOP || tau_g.norm() > TAU_STOP) {
        printf("|F|=%.1f N, |T|=%.2f N·m over limit -> stop\n", f_tool.norm(), tau_g.norm());
        break;
      }

      if (!no_trans) {
        Vec3 acc = (R_t * deadband(f_tool, DEADBAND_N) - DAMP * v) / MASS;
        double an = acc.norm();
        if (an > A_MAX) acc *= A_MAX / an;
        v += acc * dt;
        double vn = v.norm();
        if (vn > V_MAX) v *= V_MAX / vn;
      }
      for (int i = 0; i < 3; ++i) {
        double tau_db = sgn(tau_g[i]) * std::max(std::abs(tau_g[i]) - TAU_DEADBAND[i], 0.0);
        w[i] += dt * (rot_mask[i] * tau_db - rot_damp[i] * w[i]) / rot_inertia[i];
        w[i] = std::clamp(w[i] * rot_mask[i], -w_max[i], w_max[i]);
      }

      if (robot) {
        Vec3 pG_new = pG + v * dt * 1000.0;
        Vec3 off = pG_new - pG0;
        if (off.norm() > RADIUS_MM) {
          pG_new = pG0 + off * (RADIUS_MM / off.norm());
          v.setZero();
        }
        Mat3 R_new = R_t * exp_so3(w * dt);
        if (deg(rot_err(R_new, R0).norm()) > ROT_LIMIT_DEG) {
          R_new = R_t;
          w.setZero();
        }
        Vec3 p_fl = pG_new - R_new * (G * 1000.0);
        Vec6 q_new = ik_step(q_cmd, p_fl, R_new);
        double m_new = sing_margin(q_new), m_old = sing_margin(q_cmd);
        bool too_close = m_new < std::sin(rad(SING_DEG)) && m_new < m_old;
        if ((q_new - q_cmd).cwiseAbs().maxCoeff() > JSTEP_MAX_DEG || too_close) {
          v.setZero();
          w.setZero();
          q_new = q_cmd;
        } else {
          pG = pG_new;
          R_t = R_new;
        }
        hist.push_back(q_new);
        if (hist.size() > hist_len) hist.pop_front();
        Vec6 q_act;
        if (!mon->read(*robot, q_act)) {
          if (mon->bad > 25) {
            printf("robot state stream lost -> stop\n");
            break;
          }
        } else {
          size_t k = 0;
          double best = INFINITY;
          std::vector<double> errs(hist.size());
          for (size_t j = 0; j < hist.size(); ++j) {
            errs[j] = (hist[j] - q_act).cwiseAbs().maxCoeff();
            if (errs[j] < best) {                              // first minimum (np.argmin)
              best = errs[j];
              k = j;
            }
          }
          lag = errs[k];
          delay_ms = double(hist.size() - 1 - k) * dt * 1000.0;
          raw_lag = errs.back();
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
          printf("ServoJ error %d -> stop\n", err);
          break;
        }
        q_cmd = q_new;
        if (n % 50 == 0) R_t = orthonormalize(R_t);
      }

      const double busy = now() - t0;
      worst = std::max(worst, busy);
      ++n;
      if (n % (int)(RATE_HZ / 5) == 0) {
        std::string extra;
        if (robot)
          extra = fmt(" | moved %5.1f mm rot %5.1f deg lag %4.2f deg (raw %4.2f, delay %3.0f ms)", (pG - pG0).norm(),
                      deg(rot_err(R_t, R0).norm()), lag, raw_lag, delay_ms);
        printf("F[N] %6.1f %6.1f %6.1f  T_grip[N·m] %+5.2f %+5.2f %+5.2f | v %5.1f mm/s w %5.1f deg/s%s | "
               "%4.1f ms (worst %4.1f)\n",
               f_tool[0], f_tool[1], f_tool[2], tau_g[0], tau_g[1], tau_g[2], v.norm() * 1e3, deg(w.norm()),
               extra.c_str(), busy * 1e3, worst * 1e3);
        worst = 0.0;
      }
      t_next += dt * SERVO_PACE;   // controller plays ServoJ slightly slower than cmdT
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

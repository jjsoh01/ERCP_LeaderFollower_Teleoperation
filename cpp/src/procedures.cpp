#include "procedures.hpp"

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

// ---- gravity ------------------------------------------------------------------
void Gravity::set_ref(const Mat3& R_bs) {
  g0 = R_bs.transpose() * G_BASE;
  has_ref = true;
}

Wrench Gravity::correct(const Wrench& ft, const Mat3& R_bs) const {
  Wrench out = ft;
  if (!has_ref || m == 0.0) return out;
  Vec3 dF = m * (R_bs.transpose() * G_BASE - g0);
  Vec3 dT = c.cross(dF);
  for (int i = 0; i < 3; ++i) {
    out[i] -= dF[i];
    out[3 + i] -= dT[i];
  }
  return out;
}

Gravity Gravity::load(const std::string& path) {
  Gravity g;
  if (!file_exists(path)) return g;
  Json d = Json::load(path);
  g.m = d.at("m").num();
  const Json& c = d.at("c");
  for (int i = 0; i < 3; ++i) g.c[i] = c.a.at(i).num();
  return g;
}

void Gravity::save(const std::string& path) const {
  FILE* f = fopen(path.c_str(), "w");
  if (!f) throw Fatal("cannot write " + path);
  fprintf(f, "{\n \"m\": %.17g,\n \"c\": [\n  %.17g,\n  %.17g,\n  %.17g\n ]\n}", m, c[0], c[1], c[2]);
  fclose(f);
}

// ---- sensor axes ------------------------------------------------------------------
Mat3 SensorAxes::R_ts() const {
  Vec3 s(axis_sign[0], axis_sign[1], axis_sign[2]);
  return s.asDiagonal() * rot_z(rad(rz_deg));
}

void SensorAxes::save(const std::string& path) const {
  FILE* f = fopen(path.c_str(), "w");
  if (!f) throw Fatal("cannot write " + path);
  fprintf(f, "{\n \"sensor_rz_deg\": %.1f,\n \"axis_sign\": [\n  %d,\n  %d,\n  %d\n ],\n"
             " \"torque_sign\": [\n  %d,\n  %d,\n  %d\n ]\n}",
          rz_deg, axis_sign[0], axis_sign[1], axis_sign[2], torque_sign[0], torque_sign[1], torque_sign[2]);
  fclose(f);
}

SensorAxes load_axes(const SensorAxes& defaults, bool ignore_file) {
  SensorAxes ax = defaults;
  const char* src = "file constants";
  if (file_exists(AXES_FILE) && !ignore_file) {
    Json d = Json::load(AXES_FILE);
    ax.rz_deg = d.at("sensor_rz_deg").num();
    for (int i = 0; i < 3; ++i) ax.axis_sign[i] = (int)d.at("axis_sign").a.at(i).num();
    if (const Json* t = d.get("torque_sign"))
      for (int i = 0; i < 3; ++i) ax.torque_sign[i] = (int)t->a.at(i).num();
    src = AXES_FILE;
  }
  printf("sensor -> tool: SENSOR_RZ_DEG = %.1f, AXIS_SIGN = %s, TORQUE_SIGN = %s  (%s)\n", ax.rz_deg,
         tuple_str(ax.axis_sign.data(), 3).c_str(), tuple_str(ax.torque_sign.data(), 3).c_str(), src);
  return ax;
}

// ---- measurements -------------------------------------------------------------------
Vec6 mean_ft(FTSensor& ft, double sec) {
  Vec6 acc = Vec6::Zero();
  int n = 0;
  double t0 = now();
  while (now() - t0 < sec) {
    check_stop();
    if (auto d = ft.read_ft()) {
      for (int i = 0; i < 6; ++i) acc[i] += d->ft[i];
      ++n;
    }
  }
  return acc / std::max(n, 1);
}

static double wrap180(double x) {   // Python's (x + 180) % 360 - 180
  double r = std::fmod(x + 180.0, 360.0);
  if (r < 0) r += 360.0;
  return r - 180.0;
}

void solve_axes(const Vec3& fx_s, const Vec3& fy_s, double& th, std::array<int, 3>& sign,
                double& disagree) {
  double ax = deg(std::atan2(fx_s[1], fx_s[0]));
  double ay = deg(std::atan2(fy_s[1], fy_s[0]));
  bool mirrored = (fx_s[0] * fy_s[1] - fx_s[1] * fy_s[0]) < 0;   // left-handed in x-y
  double th1 = -ax;                                               // Rz(th) maps fx onto +x
  double th2 = mirrored ? (-90.0 - ay) : (90.0 - ay);             // ... and fy onto +y (or -y)
  double d = wrap180(th2 - th1);
  th = wrap180(th1 + d / 2);
  sign = mirrored ? std::array<int, 3>{1, -1, 1} : std::array<int, 3>{1, 1, 1};
  disagree = std::abs(d);
}

SensorAxes calib_axes(Robot& robot, FTSensor& ft, double dt,
                      const std::array<int, 3>& torque_sign_default, double dist_mm) {
  Vec6 q0 = stable_q(robot);
  Mat4 T0 = fk(q0);
  Mat3 R0 = T0.block<3, 3>(0, 0);
  printf("bias: hands off ...\n");
  ft.set_bias(300);

  auto move = [&](Vec6 q, const Vec3& d_mm, double speed = 20.0) {
    int steps = std::max(1, (int)(d_mm.norm() / speed / dt));
    Vec3 p_start = fk(q).block<3, 1>(0, 3);
    for (int k = 1; k <= steps; ++k) {
      check_stop();
      q = ik_step(q, p_start + d_mm * double(k) / steps, R0);
      if (robot.servo_j(q, dt)) throw std::runtime_error("ServoJ error");
      sleep_s(dt);
    }
    return q;
  };

  // keep the robot still; return the mean wrench once cond(F) held for sec_needed
  auto hold_and_read = [&](const Vec6& q, const std::function<bool(const Vec3&)>& cond,
                           double sec_needed, double timeout = 30.0) {
    double t0 = now(), t_ok = -1.0;
    Vec6 acc = Vec6::Zero();
    int n = 0;
    while (now() - t0 < timeout) {
      check_stop();
      robot.servo_j(q, dt);
      if (auto d = ft.read_ft()) {
        Vec6 w;
        for (int i = 0; i < 6; ++i) w[i] = d->ft[i];
        if (cond(w.head<3>())) {
          if (t_ok < 0) t_ok = now();
          if (now() - t_ok > 0.3) {
            acc += w;
            ++n;
          }
          if (now() - t_ok > sec_needed) return Vec6(acc / std::max(n, 1));
        } else {
          t_ok = -1.0;
          acc.setZero();
          n = 0;
        }
      }
      sleep_s(dt);
    }
    throw Fatal("timed out waiting (30 s) -> run --calib-axes again");
  };

  Vec6 meas[2];
  Vec6 q = q0;
  const char* names[2] = {"X", "Y"};
  const char* arrows[2] = {"RED", "GREEN"};
  for (int col = 0; col < 2; ++col) {
    Vec3 d = R0.col(col) * dist_mm;
    printf("\nwatch: robot moves %.0f mm along tool +%s (%s arrow in the web app) and back\n", dist_mm,
           names[col], arrows[col]);
    fflush(stdout);
    q = move(q, d);
    sleep_s(0.4);
    q = move(q, -d);
    printf("now push the HANDLE ~10 N in that SAME direction and hold ~1 s ...\n");
    fflush(stdout);
    meas[col] = hold_and_read(q, [](const Vec3& f) { return f.head<2>().norm() > 5.0; }, 1.0);
    printf("  measured (sensor frame) F = %s N, T = %s N·m  -> release\n", vstr(meas[col].head<3>(), 2).c_str(),
           vstr(meas[col].tail<3>(), 3).c_str());
    fflush(stdout);
    hold_and_read(q, [](const Vec3& f) { return f.norm() < 2.0; }, 0.5);
  }

  SensorAxes out;
  double disagree;
  solve_axes(meas[0].head<3>(), meas[1].head<3>(), out.rz_deg, out.axis_sign, disagree);
  Mat3 R_ts = out.R_ts();
  double det_ts = R_ts.determinant();
  // handle below the sensor (tool +z): push +X -> torque +Ty, push +Y -> torque -Tx
  Vec3 tx = det_ts * (R_ts * meas[0].tail<3>());
  Vec3 ty = det_ts * (R_ts * meas[1].tail<3>());
  out.torque_sign = torque_sign_default;
  struct Chk { int i; double val; int want; const char* label; };
  const Chk chks[2] = {{1, tx[1], +1, "Ty on X push"}, {0, ty[0], -1, "Tx on Y push"}};
  for (const Chk& c : chks) {
    if (std::abs(c.val) < 0.2)
      printf("  %s: %+.2f N·m too small to judge (push lower on the handle) -> torque sign %c unchanged\n",
             c.label, c.val, "xyz"[c.i]);
    else
      out.torque_sign[c.i] = (int)sgn(c.val) * c.want;
  }
  out.torque_sign[2] = (int)std::lround(torque_sign_default[2] * det_ts);   // keep tool-z (J6) as it was
  out.rz_deg = std::round(out.rz_deg * 10.0) / 10.0;
  printf("\nresult: SENSOR_RZ_DEG = %.1f, AXIS_SIGN = %s, TORQUE_SIGN = %s\n", out.rz_deg,
         tuple_str(out.axis_sign.data(), 3).c_str(), tuple_str(out.torque_sign.data(), 3).c_str());
  printf("X/Y pushes disagree by %.0f deg (under ~20 is fine)\n", disagree);
  if (disagree > 30) printf("pushes were not clean -> run --calib-axes again, push straight and steady\n");
  return out;
}

Gravity identify(Robot& robot, FTSensor& ft, const Mat3& R_ts, double dt) {
  Vec6 q0 = stable_q(robot);
  const int poses[8][2] = {{0, 0}, {0, -60}, {0, 60}, {20, 0}, {-20, 0}, {20, -60}, {-20, 60}, {0, 0}};
  std::vector<Vec3> gs;
  std::vector<Vec6> ws;
  Vec6 q = q0;
  for (const auto& p : poses) {
    Vec6 q_goal = q0;
    q_goal[4] += p[0];
    q_goal[5] += p[1];
    q = ramp_to(robot, q, q_goal, dt);
    sleep_s(0.6);
    check_stop();
    Mat3 R_bs = fk(q).block<3, 3>(0, 0) * R_ts;
    gs.push_back(R_bs.transpose() * G_BASE);
    ws.push_back(mean_ft(ft));
    printf("  dJ5 %+3d dJ6 %+4d: F %s  T %s\n", p[0], p[1], vstr(ws.back().head<3>(), 2).c_str(),
           vstr(ws.back().tail<3>(), 3).c_str());
    fflush(stdout);
  }
  const int N = (int)gs.size() - 1;
  std::vector<Vec3> dg(N), dF(N), dT(N);
  double num = 0.0, den = 0.0;
  for (int i = 0; i < N; ++i) {
    dg[i] = gs[i + 1] - gs[0];
    dF[i] = ws[i + 1].head<3>() - ws[0].head<3>();
    dT[i] = ws[i + 1].tail<3>() - ws[0].tail<3>();
    num += dg[i].dot(dF[i]);
    den += dg[i].squaredNorm();
  }
  double m = num / den;
  Eigen::MatrixXd A(3 * N, 3);
  Eigen::VectorXd b(3 * N);
  for (int i = 0; i < N; ++i) {
    A.block<3, 3>(3 * i, 0) = -skew(m * dg[i]);
    b.segment<3>(3 * i) = dT[i];
  }
  Vec3 c = A.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b);
  double resF = 0.0, resT = 0.0;
  for (int i = 0; i < N; ++i) {
    resF = std::max(resF, (dF[i] - m * dg[i]).norm());
    resT = std::max(resT, (dT[i] - c.cross(m * dg[i])).norm());
  }
  double drift = (ws.back().head<3>() - ws[0].head<3>()).norm();
  printf("tool-side mass m = %.3f kg, COM c = %s mm (sensor frame)\n", m, vstr(c * 1000.0, 1).c_str());
  printf("fit residual: force %.2f N, torque %.3f N·m; return-to-start drift %.2f N (large = cable pulling or slipping)\n",
         resF, resT, drift);
  Gravity g;
  g.m = m;
  g.c = c;
  return g;
}

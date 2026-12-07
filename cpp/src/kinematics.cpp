#include "kinematics.hpp"

#include <algorithm>
#include <cmath>

const Vec3 G_BASE(0.0, 0.0, -9.81);

namespace {
struct DHRow { double a, alpha, d; };
const DHRow DH[6] = {{0.0, M_PI / 2, 152.0},  {-425.0, 0.0, 0.0},      {-395.0, 0.0, 0.0},
                     {0.0, M_PI / 2, 102.0}, {0.0, -M_PI / 2, 102.0}, {0.0, 0.0, 100.0}};

Mat4 dh(double a, double al, double d, double th) {
  double ca = std::cos(al), sa = std::sin(al), ct = std::cos(th), st = std::sin(th);
  Mat4 T;
  T << ct, -st * ca, st * sa, a * ct,
       st, ct * ca, -ct * sa, a * st,
       0.0, sa, ca, d,
       0.0, 0.0, 0.0, 1.0;
  return T;
}
}  // namespace

std::array<Mat4, 7> fk_frames(const Vec6& q_deg) {
  std::array<Mat4, 7> fr;
  fr[0].setIdentity();
  for (int i = 0; i < 6; ++i) fr[i + 1] = fr[i] * dh(DH[i].a, DH[i].alpha, DH[i].d, rad(q_deg[i]));
  return fr;
}

Mat4 fk(const Vec6& q_deg) { return fk_frames(q_deg)[6]; }

Mat6 jacobian(const Vec6& q_deg) {
  auto fr = fk_frames(q_deg);
  Vec3 pe = fr[6].block<3, 1>(0, 3) / 1000.0;
  Mat6 J;
  for (int i = 0; i < 6; ++i) {
    Vec3 z = fr[i].block<3, 1>(0, 2), o = fr[i].block<3, 1>(0, 3) / 1000.0;
    J.block<3, 1>(0, i) = z.cross(pe - o);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

Mat3 skew(const Vec3& v) {
  Mat3 S;
  S << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
  return S;
}

Mat3 exp_so3(const Vec3& w) {
  double th = w.norm();
  if (th < 1e-12) return Mat3::Identity();
  Mat3 K = skew(w / th);
  return Mat3::Identity() + std::sin(th) * K + (1 - std::cos(th)) * K * K;
}

Vec3 rot_err(const Mat3& R_target, const Mat3& R) {
  Mat3 Re = R_target * R.transpose();
  double c = std::clamp((Re.trace() - 1) / 2, -1.0, 1.0);
  double ang = std::acos(c);
  if (ang < 1e-9) return Vec3::Zero();
  Vec3 v(Re(2, 1) - Re(1, 2), Re(0, 2) - Re(2, 0), Re(1, 0) - Re(0, 1));
  return v * (ang / (2 * std::sin(ang)));
}

Mat3 orthonormalize(const Mat3& R) {
  Eigen::JacobiSVD<Mat3> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
  return svd.matrixU() * svd.matrixV().transpose();
}

Vec6 ik_step(const Vec6& q_deg, const Vec3& p_t_mm, const Mat3& R_t, int iters, double lam) {
  Vec6 q = q_deg;
  for (int k = 0; k < iters; ++k) {
    Mat4 T = fk(q);
    Vec6 e;
    e.head<3>() = (p_t_mm - T.block<3, 1>(0, 3)) / 1000.0;
    e.tail<3>() = rot_err(R_t, T.block<3, 3>(0, 0));
    if (e.norm() < 1e-7) break;
    Mat6 J = jacobian(q);
    Mat6 A = J * J.transpose() + lam * lam * Mat6::Identity();
    Vec6 dq = J.transpose() * A.partialPivLu().solve(e);
    q += dq * (180.0 / M_PI);
  }
  return q;
}

Mat3 rot_z(double a) {
  double c = std::cos(a), s = std::sin(a);
  Mat3 R;
  R << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
  return R;
}

Vec3 deadband(const Vec3& x, double th) {
  double n = x.norm();
  return n <= th ? Vec3::Zero() : Vec3(x * (n - th) / n);
}

Mat3 j1_frame(const Vec3& p_mm, const Mat3* prev) {
  double rn = std::hypot(p_mm[0], p_mm[1]);
  if (rn < 50.0) return prev ? *prev : Mat3::Identity();
  Vec3 r(p_mm[0] / rn, p_mm[1] / rn, 0.0);
  Mat3 M;
  M << -r[1], r[0], 0.0, r[0], r[1], 0.0, 0.0, 0.0, 1.0;
  return M;
}

double sing_margin(const Vec6& q) {
  return std::min(std::abs(std::sin(rad(q[4]))), std::abs(std::sin(rad(q[2]))));
}

Vec6 sing_slide(const Vec6& q_deg, const Vec6& dq_deg) {
  double s4 = std::sin(rad(q_deg[4])), s2 = std::sin(rad(q_deg[2]));
  int i = std::abs(s4) < std::abs(s2) ? 4 : 2;
  Vec6 g = Vec6::Zero();
  double qi = rad(q_deg[i]);
  g[i] = sgn(std::sin(qi)) * std::cos(qi);           // d|sin q_i| / dq_i
  Mat6 J = jacobian(q_deg);
  Mat6 Jp = J.transpose() * (J * J.transpose() + 0.01 * 0.01 * Mat6::Identity()).inverse();
  Vec6 xi = J * (dq_deg * (M_PI / 180.0));             // Cartesian step of the flange
  Vec6 h = Jp.transpose() * g;                         // margin change ~ h . xi
  double hx = h.dot(xi);
  if (hx >= 0.0) return dq_deg;
  return (Jp * (xi - hx / h.dot(h) * h)) * (180.0 / M_PI);
}

std::string sing_name(const Vec6& q) {
  return std::abs(std::sin(rad(q[4]))) < std::abs(std::sin(rad(q[2]))) ? "J5 near 0/180 (wrist)"
                                                                       : "J3 near 0 (arm stretched)";
}

// FR5 kinematics: standard DH (manual), mm / deg at the interface.
// Checked (Python version) against the robot: pos < 0.5 mm, ori 0.003 deg.
// Tool frame = flange (tool 0): origin at flange centre, z out of the flange (= J6 axis).
#pragma once
#include <array>
#include <string>

#include "util.hpp"

extern const Vec3 G_BASE;                     // gravity in base frame [m/s^2]

std::array<Mat4, 7> fk_frames(const Vec6& q_deg);
Mat4 fk(const Vec6& q_deg);
Mat6 jacobian(const Vec6& q_deg);             // linear rows m/rad, angular rows rad/rad
Mat3 skew(const Vec3& v);
Mat3 exp_so3(const Vec3& w);
Vec3 rot_err(const Mat3& R_target, const Mat3& R);   // rotation vector of R_target R^T
Mat3 orthonormalize(const Mat3& R);
// damped least squares from q toward (p_t [mm], R_t); small steps only
Vec6 ik_step(const Vec6& q_deg, const Vec3& p_t_mm, const Mat3& R_t, int iters = 3,
             double lam = 0.01);
Mat3 rot_z(double a);
Vec3 deadband(const Vec3& x, double th);      // on the vector norm
// rows: J1 direction (sideways around the base), radial (horizontal), vertical
Mat3 j1_frame(const Vec3& p_mm, const Mat3* prev);
double sing_margin(const Vec6& q_deg);
// near a singularity: drop only the part of a joint step that moves closer to it
Vec6 sing_slide(const Vec6& q_deg, const Vec6& dq_deg);
std::string sing_name(const Vec6& q_deg);

inline double rad(double d) { return d * M_PI / 180.0; }
inline double deg(double r) { return r * 180.0 / M_PI; }
inline double sgn(double x) { return (x > 0) - (x < 0); }

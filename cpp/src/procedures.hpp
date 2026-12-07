// Shared by fr5_ft_drag and fr5_check: gravity model, sensor-axes file, --calib-axes, --ident.
#pragma once
#include <array>
#include <string>

#include "ft_sensor.hpp"
#include "kinematics.hpp"
#include "robot_io.hpp"

constexpr const char* GRAV_FILE = "ft_gravity.json";
constexpr const char* AXES_FILE = "ft_axes.json";   // written by --calib-axes
constexpr const char* TUNE_FILE = "ft_tune.json";   // written by the live tuner ('s')

// Correct F/T for the change of the tool-side weight since the start-up bias.
// m: tool-side mass seen by the sensor [kg], c: its COM in sensor frame [m].
struct Gravity {
  double m = 0.0;
  Vec3 c = Vec3::Zero();
  bool has_ref = false;
  Vec3 g0 = Vec3::Zero();

  void set_ref(const Mat3& R_bs);
  Wrench correct(const Wrench& ft, const Mat3& R_bs) const;
  static Gravity load(const std::string& path);   // empty model if the file is missing
  void save(const std::string& path) const;
};

// sensor -> tool frame
struct SensorAxes {
  double rz_deg = 0.0;                  // sensor x rotated about tool z by this angle
  std::array<int, 3> axis_sign{1, 1, 1};
  std::array<int, 3> torque_sign{1, 1, 1};
  Mat3 R_ts() const;                    // diag(axis_sign) * Rz(rz)
  void save(const std::string& path) const;
};
// file constants, overridden by AXES_FILE unless ignore_file; prints the source line
SensorAxes load_axes(const SensorAxes& defaults, bool ignore_file);

Vec6 mean_ft(FTSensor& ft, double sec = 0.5);

// Sensor-frame forces measured while pushing along tool +X and tool +Y
// -> rz_deg, axis_sign, disagreement between the two pushes [deg]
void solve_axes(const Vec3& fx_s, const Vec3& fy_s, double& th, std::array<int, 3>& sign,
                double& disagree);

// Robot shows tool +X and +Y by moving 30 mm and back; you push the HANDLE the same way.
SensorAxes calib_axes(Robot& robot, FTSensor& ft, double dt,
                      const std::array<int, 3>& torque_sign_default, double dist_mm = 30.0);

// Tilt/turn the wrist (J5 +-20, J6 +-60 deg), fit tool-side mass m and COM c (sensor frame).
Gravity identify(Robot& robot, FTSensor& ft, const Mat3& R_ts, double dt);

inline Vec3 wv3(const Wrench& w, int off) { return Vec3(w[off], w[off + 1], w[off + 2]); }

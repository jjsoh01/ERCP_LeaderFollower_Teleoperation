// Small helpers shared by all programs: clock, Ctrl+C flag, errors, command line, JSON.
#pragma once
#include <atomic>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

// ---- time ---------------------------------------------------------------
double now();                 // monotonic seconds (= Python time.perf_counter)
void sleep_s(double s);       // no-op for s <= 0
void sleep_until(double t);   // sleep to absolute now()-time t

// ---- stop / errors --------------------------------------------------------
// Python's SystemExit(msg): print msg, run cleanup, exit 1.
struct Fatal : std::runtime_error {
  using std::runtime_error::runtime_error;
};
// Python's KeyboardInterrupt.
struct Interrupted : std::exception {
  const char* what() const noexcept override { return "interrupted"; }
};
extern std::atomic<bool> g_stop;
void install_sigint();        // Ctrl+C -> g_stop = true
void check_stop();            // throws Interrupted if g_stop

// ---- formatting -----------------------------------------------------------
std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
// "[ 1.23 -4.5 ]" like np.round(v, prec)
std::string vec_str(const double* v, int n, int prec);
template <class D>
std::string vstr(const Eigen::MatrixBase<D>& v, int prec) {
  Eigen::VectorXd x = v;   // evaluates expressions like c * 1000.0
  return vec_str(x.data(), (int)x.size(), prec);
}
std::string tuple_str(const int* v, int n);   // "(1, -1, 1)"
bool file_exists(const std::string& path);
std::string json_str(const std::string& s);   // quoted + escaped JSON string

// ---- command line (minimal argparse) ----------------------------------------
class Args {
 public:
  Args(std::string prog, std::string desc) : prog_(std::move(prog)), desc_(std::move(desc)) {}
  void flag(const std::string& name, const std::string& help);
  void opt(const std::string& name, const std::string& def, const std::string& help);
  void parse(int argc, char** argv);   // exits on -h or error; --describe prints the options as JSON
  bool on(const std::string& name) const;
  bool given(const std::string& name) const;   // option given on the command line
  std::string str(const std::string& name) const;
  double num(const std::string& name) const;
  long integer(const std::string& name) const;   // accepts 0x.. too
 private:
  struct Item { bool is_flag; std::string def, help, val; bool set = false; };
  std::string prog_, desc_;
  std::vector<std::string> order_;
  std::map<std::string, Item> items_;
  void usage() const;
};

// ---- JSON (only what the data files need) -----------------------------------
struct Json {
  enum Type { Null, Bool, Num, Str, Arr, Obj } t = Null;
  bool b = false;
  double n = 0.0;
  std::string s;
  std::vector<Json> a;
  std::vector<std::pair<std::string, Json>> o;   // keeps file order

  const Json* get(const std::string& key) const;
  const Json& at(const std::string& key) const;  // throws if missing
  double num() const;
  static Json parse(const std::string& text);    // throws std::runtime_error
  static Json load(const std::string& path);     // throws if unreadable / bad
};

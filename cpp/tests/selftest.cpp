// Offline checks (no hardware): sensor frame/CRC round trip, JSON reader, and a numeric dump
// of the kinematics so it can be compared with the Python version:
//   build/selftest                 -> prints "OK"/"FAIL" lines
//   build/selftest --dump          -> "name v1 v2 ..." lines for tests/compare_python.py
#include <cmath>
#include <cstdio>
#include <cstring>

#include "ft_sensor.hpp"
#include "kinematics.hpp"
#include "util.hpp"

static int fails = 0;
static void check(bool ok, const char* what) {
  printf("%s %s\n", ok ? "OK  " : "FAIL", what);
  if (!ok) ++fails;
}

template <class M>
static void dump(const char* name, const M& m) {
  printf("%s", name);
  for (int i = 0; i < m.size(); ++i) printf(" %.15g", m.data()[i]);   // column-major
  printf("\n");
}

static const double QS[4][6] = {{0, -90, 90, -90, -90, 0},
                                {10.5, -75.2, 100.3, -110.0, -80.0, 30.0},
                                {-45, -100, 60, -50, 95, -120},
                                {120, -60, 120, -150, -30, 170}};

int main(int argc, char** argv) {
  bool dump_mode = argc > 1 && strcmp(argv[1], "--dump") == 0;
  if (dump_mode) {
    for (int k = 0; k < 4; ++k) {
      Vec6 q = Eigen::Map<const Vec6>(QS[k]);
      printf("# q%d\n", k);
      dump("fk", fk(q));
      dump("jac", jacobian(q));
      Mat4 T = fk(q);
      Vec3 p = T.block<3, 1>(0, 3) + Vec3(5.0, -3.0, 4.0);
      Mat3 R = T.block<3, 3>(0, 0) * exp_so3(Vec3(0.02, -0.01, 0.03));
      dump("ik", ik_step(q, p, R));
      dump("rot_err", rot_err(R, T.block<3, 3>(0, 0)));
      Vec6 dq;
      dq << 0.3, -0.2, 0.1, 0.4, -0.5, 0.2;
      dump("sing_slide", sing_slide(q, dq));
      printf("sing_margin %.15g\n", sing_margin(q));
      dump("j1_frame", j1_frame(T.block<3, 1>(0, 3), nullptr));
      Mat3 Rn = R + 0.001 * Mat3::Ones();
      dump("orthonormalize", orthonormalize(Rn));
    }
    return 0;
  }

  // sensor frames
  Bytes req = ft_build_request(0x10, 0x0D, "RDTQ");
  check(req.size() == 16 && req[0] == 0x55 && req.back() == 0xAA, "request frame shape");
  printf("     RDTQ request: %s\n", hex(req).c_str());   // compare_python.py checks the bytes
  const float vals[6] = {1.5f, -2.25f, 10.0f, 0.125f, -0.5f, 0.0f};
  Bytes body = {0x01, 0x10, 27, 0x0D, 0x13, 27};
  for (float v : vals) {
    uint8_t b[4];
    memcpy(b, &v, 4);
    body.insert(body.end(), b, b + 4);
  }
  uint16_t c = ft_crc16(body.data(), body.size());
  Bytes rep = {0x55};
  rep.insert(rep.end(), body.begin(), body.end());
  rep.push_back(c >> 8);
  rep.push_back(c & 0xFF);
  rep.push_back(0xAA);
  check(rep.size() == 34 && ft_check_reply(rep, 0x0D).empty(), "reply CRC round trip");
  FTData d = ft_parse(rep);
  check(d.ft[1] == -2.25 && d.ft[3] == 0.125 && d.index == 3 && d.fail && d.temp == 27, "reply parse");
  rep[10] ^= 1;
  check(!ft_check_reply(rep, 0x0D).empty(), "corrupted reply rejected");

  // JSON
  Json j = Json::parse(R"({"m": 0.66, "c": [0.02, -0.016, 0.09], "s": "x", "b": true, "n": null})");
  check(j.at("m").num() == 0.66 && j.at("c").a.size() == 3 && j.at("c").a[1].num() == -0.016, "JSON parse");
  bool threw = false;
  try { Json::parse("{\"a\": }"); } catch (const std::exception&) { threw = true; }
  check(threw, "JSON rejects bad input");

  // kinematics self-consistency
  Vec6 q = Eigen::Map<const Vec6>(QS[1]);
  Mat4 T = fk(q);
  Vec6 qi = ik_step(q + Vec6::Constant(0.5), T.block<3, 1>(0, 3), T.block<3, 3>(0, 0), 20);
  check((qi - q).cwiseAbs().maxCoeff() < 1e-6, "IK converges back to the start pose");
  Mat6 J = jacobian(q);
  Vec6 dq = Vec6::Constant(1e-6);
  Mat4 T2 = fk(q + dq * (180.0 / M_PI));
  Vec3 dp = (T2.block<3, 1>(0, 3) - T.block<3, 1>(0, 3)) / 1000.0;
  check((J.topRows<3>() * dq - dp).norm() < 1e-9, "Jacobian matches finite difference");
  check(std::abs(orthonormalize(T.block<3, 3>(0, 0) * 1.001).determinant() - 1.0) < 1e-12, "orthonormalize");

  printf("%s\n", fails ? "SOME CHECKS FAILED" : "all checks passed");
  return fails ? 1 : 0;
}

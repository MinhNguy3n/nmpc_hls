// C++ unit tests for the core (own minimal CHECK macros; no framework). Self-contained cases here; the bit-for-bit
// cases against Python/numpy come from a vector file written by app/x500/sitl/cpp_vectors.py:
//   x500_core_tests [VECTORS.bin]
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "x500/node_core.hpp"
#include "x500/plan.hpp"
#include "x500/pyarith.hpp"
#include "x500/vehicle.hpp"

using namespace x500;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond)                                                              \
  do {                                                                           \
    if (cond) {                                                                  \
      g_pass++;                                                                  \
    } else {                                                                     \
      g_fail++;                                                                  \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);      \
    }                                                                            \
  } while (0)

static bool same(double a, double b) { return std::memcmp(&a, &b, 8) == 0 || (std::isnan(a) && std::isnan(b)); }

static void test_python_semantics() {
  CHECK(py_repr(0.1) == "0.1");
  CHECK(py_repr(10.0) == "10.0");
  CHECK(py_repr(0.03) == "0.03");
  CHECK(py_repr(1e-05) == "1e-05");
  CHECK(py_repr(0.0001) == "0.0001");
  CHECK(py_repr(1e16) == "1e+16");
  CHECK(py_repr(123456789012345.0) == "123456789012345.0");
  CHECK(py_repr(-2.5) == "-2.5");
  CHECK(py_repr(0.042) == "0.042");
  CHECK(fmt_g9(6.0) == "6");
  CHECK(fmt_g9(-0.0) == "-0");
  CHECK(fmt_g9(1e-5) == "1e-05");
  CHECK(fmt_g9(NAN) == "nan");
  CHECK(fmt_f(INFINITY, 3) == "inf");
  CHECK(same(py_mod(-1.0, 2 * PI), -1.0 + 2 * PI));
  CHECK(same(py_mod(0.0, -3.0), -0.0));
  CHECK(same(py_min(NAN, 1.0), NAN) && same(py_min(1.0, NAN), 1.0));
  CHECK(same(py_max(-1.0, NAN), -1.0));
  CHECK(same(py_hypot(3.0, 4.0), 5.0));
  const double xp[5] = {0, 1, 2, 3, 4}, fp[5] = {0, 10, 20, 30, 40};
  CHECK(same(np_interp(-1, xp, fp, 5), 0.0) && same(np_interp(5, xp, fp, 5), 40.0));
  CHECK(same(np_interp(2, xp, fp, 5), 20.0) && same(np_interp(2.5, xp, fp, 5), 25.0));
  CHECK(same(np_interp(4, xp, fp, 5), 40.0));
}

static void test_reply_and_request() {
  Reply r;
  std::string u = "u";
  for (int i = 0; i < 75; i++) u += " " + std::to_string(i) + ".5";
  CHECK(!parse_reply_line(u, r) && r.has_u && same(r.useq[74], 74.5));
  CHECK(!parse_reply_line("Jrecomputed 1.250000", r) && same(r.J, 1.25));
  CHECK(!parse_reply_line("t_srv 1.5 2.5", r) && same(r.t_srv[1], 2.5));
  CHECK(parse_reply_line("end", r));
  bool threw = false;
  try {
    parse_reply_line("error bad request", r);
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);
  double x[12] = {}, xref[300] = {}, uc[3] = {-0.0, 1.0, 2.0}, w[75] = {};
  const std::string t = request_text(6, x, xref, uc, w);
  CHECK(t.rfind("6 0 0", 0) == 0 && t.back() == '\n');
  CHECK(t.find(" -0 1 2 ") != std::string::npos);
  int n = 0;
  for (char c : t) n += c == ' ';
  CHECK(n == 12 + 300 + 3 + 75);
}

static void test_plan_and_sequencer() {
  Point pt;
  Consts c(pt);
  X12 x0{};
  x0[0] = 2.0;
  x0[2] = 1.5;
  double useq[75];
  for (int i = 0; i < 75; i++) useq[i] = (i % 3 == 0) ? 50.0 : 0.0;
  Plan p;
  p.t_apply = 10.0;
  std::copy(useq, useq + 75, p.useq);
  p.states = solver_rollout(x0, useq, c);
  p.make_tables(pt.u_scale());
  double a[3], v[3], b[3], w[3];
  p.setpoint(9.0, a, v);  // before t_apply: the first stage
  CHECK(same(a[0], p.states[9]) && same(v[0], 50.0 * pt.u_scale()[0]));
  p.setpoint(100.0, b, w);  // clipped to the last stage
  CHECK(std::isfinite(b[0]) && same(w[0], v[0]));
  Sequencer s;
  s.update(useq);
  CHECK(same(s.u_curr[0], 50.0) && same(s.warm[72], useq[72]) && same(s.warm[69], useq[72]));
}

static void test_args() {
  Config c = parse_args({"--mode", "px4cl", "--ref", "R2", "--remote", "h:1", "--charge-fixed", "0.042", "--seed=7",
                         "--gc-pause-active", "--lean-callbacks", "--state-est", "n2b"});
  CHECK(c.ref == "R2" && c.seed == 7 && *c.charge_fixed == 0.042 && c.state_est == "n2b");
  bool threw = false;
  try {
    parse_args({"--mode", "px4cl", "--remote", "h:1"});  // no fixed charge
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);
  threw = false;
  try {
    parse_args({"--mode", "b0", "--remote", "h:1", "--charge-fixed", "0.04"});
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);
  const Point p = load_point(std::string(X500_POINTS_DIR) + "/x500_est_h0.json");
  CHECK(p.name == "x500_est_h0" && same(p.tau_xy, 0.2848) && same(p.v_xy_box, 0.7778) && same(p.Kd_xy, 0.2));
  // NMPC 2027: --mode sqp (no --remote; --variant A|B, --conv for B only, --sqp-weights required), and its point
  c = parse_args({"--mode", "sqp", "--ref", "R3", "--charge-fixed", "0.042", "--variant", "B", "--conv",
                  "--sqp-weights", "W8m-rhalf", "--state-est", "n2b", "--ref-start"});
  CHECK(c.mode == "sqp" && c.sqp_variant == "B" && c.sqp_conv && c.sqp_weights == "W8m-rhalf" && c.ref == "R3");
  CHECK(parse_args({"--mode", "px4cl", "--remote", "h:1", "--charge-fixed", "0.04"}).mode == "px4cl");
  const std::vector<std::vector<std::string>> bad = {
      {"--mode", "sqp", "--remote", "h:1", "--charge-fixed", "0.04", "--sqp-weights", "W8m-r2"},  // remote
      {"--mode", "sqp", "--charge-fixed", "0.04"},                                                // no weights
      {"--mode", "sqp", "--charge-fixed", "0.04", "--variant", "A", "--conv", "--sqp-weights", "W8m-r2"},
      {"--mode", "sqp", "--charge-fixed", "0.04", "--variant", "C", "--sqp-weights", "W8m-r2"},
      {"--mode", "px4cl", "--remote", "h:1", "--charge-fixed", "0.04", "--variant", "B"},          // px4cl + sqp flag
      {"--mode", "sqp", "--ref", "R4", "--charge-fixed", "0.04", "--sqp-weights", "W8m-r2"}};
  for (const auto& b : bad) {
    threw = false;
    try {
      parse_args(b);
    } catch (const std::exception&) {
      threw = true;
    }
    CHECK(threw);
  }
  // NMPC 2027: --yaw-mode constant (R3); references.ref_yaw(name, t, "constant") = math.pi / 2
  c = parse_args({"--mode", "sqp", "--ref", "R3", "--yaw-mode", "constant", "--charge-fixed", "0.042", "--sqp-weights",
                  "W8m-r2"});
  CHECK(c.yaw_mode == "constant" && same(PI / 2, 1.5707963267948966));
  threw = false;
  try {
    parse_args({"--mode", "sqp", "--yaw-mode", "spin", "--charge-fixed", "0.04", "--sqp-weights", "W8m-r2"});
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);
  const Point q = load_point(std::string(X500_POINTS_DIR) + "/x500_est_h0_sat9.json");
  CHECK(q.name == "x500_est_h0_sat9" && same(q.a_xy_max, 1.553751359583701) && same(q.tau_xy, 0.2848));
}

// ---- vectors from cpp_vectors.py: records [u8 kind][payload]
static void test_vectors(const char* path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    std::fprintf(stderr, "cannot read %s\n", path);
    g_fail++;
    return;
  }
  std::vector<char> b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  size_t i = 0;
  auto d = [&]() {
    double v;
    std::memcpy(&v, b.data() + i, 8);
    i += 8;
    return v;
  };
  auto u32 = [&]() {
    uint32_t v;
    std::memcpy(&v, b.data() + i, 4);
    i += 4;
    return v;
  };
  long n[16] = {}, bad[16] = {};
  while (i < b.size()) {
    const uint8_t kind = static_cast<uint8_t>(b[i++]);
    n[kind]++;
    bool ok = true;
    if (kind == 1) {  // hypot: a b r
      const double a = d(), bb = d(), r = d();
      ok = same(py_hypot(a, bb), r);
    } else if (kind == 2) {  // interp: x, n, xp[n], fp[n], r
      const double x = d();
      const uint32_t m = u32();
      std::vector<double> xp(m), fp(m);
      for (auto& v : xp) v = d();
      for (auto& v : fp) v = d();
      const double r = d();
      ok = same(np_interp(x, xp.data(), fp.data(), m), r);
    } else if (kind == 3) {  // wrap_pi
      const double a = d(), r = d();
      ok = same(wrap_pi(a), r);
    } else if (kind == 4) {  // fmt_g9: v, len, text
      const double v = d();
      const uint32_t m = u32();
      std::string s(b.data() + i, m);
      i += m;
      ok = fmt_g9(v) == s;
    } else if (kind == 5 || kind == 11) {  // odometry_lean: fields(13 doubles), valid, pos ang vel (9); 11: frame 3
      OdomIn m;
      if (kind == 11) m.velocity_frame = VEL_FRAME_BODY_FRD;
      for (double& v : m.position) v = d();
      for (double& v : m.q) v = d();
      for (double& v : m.velocity) v = d();
      for (double& v : m.angular_velocity) v = d();
      const double valid = d();
      double ex[9];
      for (double& v : ex) v = d();
      YawUnwrapper uw;
      const State s = odometry_lean(m, uw);
      if (kind == 11) {  // go-cpp-board 2.2: refused (numpy's BLAS R @ v is not reproducible): never a valid state
        ok = !s.valid && s.reason == REFUSED_BODY_FRAME;
        (void)valid;
        if (!ok) {
          if (bad[kind] < 3) std::fprintf(stderr, "vector kind 11 #%ld accepted\n", n[kind]);
          bad[kind]++;
        }
        continue;
      }
      ok = (s.valid == (valid > 0.5));
      if (ok && s.valid)
        for (int j = 0; j < 3; j++)
          ok = ok && same(s.pos[j], ex[j]) && same(s.ang[j], ex[3 + j]) && same(s.vel[j], ex[6 + j]);
    } else if (kind == 6) {  // tilt_deg
      const double phi = d(), th = d(), r = d();
      ok = same(sv::tilt_deg(phi, th), r);
    } else if (kind == 7) {  // py_repr: v, len, text
      const double v = d();
      const uint32_t m = u32();
      std::string s(b.data() + i, m);
      i += m;
      ok = py_repr(v) == s;
    } else if (kind == 8) {  // rollout: x0(12), useq(75), states(26 x 12)
      X12 x0;
      for (double& v : x0) v = d();
      double u[75];
      for (double& v : u) v = d();
      Point pt = load_point(std::string(X500_POINTS_DIR) + "/x500_est_h0.json");
      const auto st = solver_rollout(x0, u, Consts(pt));
      for (int j = 0; j < 26 * 12; j++) ok = same(st[j], d()) && ok;
    } else if (kind == 9) {  // T @ v
      double v[3];
      for (double& x : v) x = d();
      const V3 r = t_times(v);
      for (int j = 0; j < 3; j++) ok = same(r[j], d()) && ok;
    } else if (kind == 10) {  // norm (3)
      const double a = d(), bb = d(), c = d(), r = d();
      ok = same(np_norm3(a, bb, c), r);
    } else {
      std::fprintf(stderr, "unknown vector kind %d\n", kind);
      g_fail++;
      return;
    }
    if (!ok) {
      if (bad[kind] < 3) std::fprintf(stderr, "vector kind %d #%ld differs\n", kind, n[kind]);
      bad[kind]++;
    }
  }
  for (int k = 1; k < 16; k++)
    if (n[k]) {
      std::printf("vectors kind %d: %ld cases, %ld differ\n", k, n[k], bad[k]);
      CHECK(bad[k] == 0);
    }
}

// R3 (NMPC 2027): ref_p, ref_v, ref_yaw bit for bit as references.py (values printed by Python 3.12, repr)
static void test_r3_reference() {
  struct Row { double t, p[3], v[3], yaw; };
  const Row rows[] = {
      {-0.5, {0.43, 0.0, 1.5}, {0.0, 0.0, 0.0}, 1.5707963267948966},
      {0.0, {0.43, 0.0, 1.5}, {-0.0, 0.75, 0.0}, 1.5707963267948966},
      {1.0, {-0.07418455753152063, 0.42355241874395255, 1.5}, {-0.7387542187394521, -0.1293916701131174, 0.0}, 3.3149823733065245},
      {7.3, {0.42407572061550025, 0.07113215295802706, 1.5}, {-0.12406770864772163, 0.739666954561919, 0.0}, 14.30335446632978},
      {40.0, {0.3416895868869432, 0.2610521522857647, 1.5}, {-0.4553235214286594, 0.5959702096865288, 0.0}, 71.33823818726},
      {41.0, {0.3416895868869432, 0.2610521522857647, 1.5}, {0.0, 0.0, 0.0}, 71.33823818726},
  };
  CHECK(ref::id_of("R3") == ref::R3 && ref::id_of("R1") == ref::R1 && ref::id_of("R2") == ref::R2);
  for (const Row& r : rows) {
    const V3 p = ref::ref_p(ref::R3, r.t), v = ref::ref_v(ref::R3, r.t);
    for (int j = 0; j < 3; j++) CHECK(same(p[j], r.p[j]) && same(v[j], r.v[j]));
    CHECK(same(ref::ref_yaw(ref::R3, r.t), r.yaw));
  }
}

int main(int argc, char** argv) {
  std::printf("build: %s, np.linalg.norm as %s\n",
#if defined(__aarch64__)
              "aarch64",
#else
              "x86-64/other",
#endif
              X500_NORM_FMA ? "the fused chain (aarch64 OpenBLAS ddot)" : "plain sums");
  test_python_semantics();
  test_reply_and_request();
  test_plan_and_sequencer();
  test_args();
  test_r3_reference();
  if (argc > 1) test_vectors(argv[1]);
  std::printf("core tests: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}

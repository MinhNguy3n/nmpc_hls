// Python / numpy arithmetic reproduced bit for bit (docs/x500/cpp_node_plan.md section 2.6). Compile with
// -ffp-contract=off and without -ffast-math: every expression below is one IEEE double operation at a time, in the
// order the Python source evaluates it.
#pragma once

#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

namespace x500 {

constexpr double PI = 3.141592653589793;  // math.pi

// Python's min(a, b) / max(a, b) for floats: the first argument unless the second compares strictly smaller
// (larger); this fixes the NaN behaviour too.
inline double py_min(double a, double b) { return (b < a) ? b : a; }
inline double py_max(double a, double b) { return (b > a) ? b : a; }

// CPython float_rem (a % b).
inline double py_mod(double vx, double wx) {
  double mod = std::fmod(vx, wx);
  if (mod != 0.0) {
    if ((wx < 0) != (mod < 0)) mod += wx;
  } else {
    mod = std::copysign(0.0, wx);
  }
  return mod;
}

// state_bridge.wrap_pi / px4_iface.wrap_pi: (a + pi) % (2 pi) - pi
inline double wrap_pi(double a) { return py_mod(a + PI, 2 * PI) - PI; }

// math.degrees / math.radians (CPython: x * (180 / pi), x * (pi / 180))
inline double degrees(double x) { return x * (180.0 / PI); }
inline double radians(double x) { return x * (PI / 180.0); }

// np.nan_to_num for one float64
inline double nan_to_num(double v) {
  if (v != v) return 0.0;
  if (v == INFINITY) return DBL_MAX;
  if (v == -INFINITY) return -DBL_MAX;
  return v;
}

// CPython 3.10 math.hypot(a, b): vector_norm over (|a|, |b|), not libm's hypot.
double py_hypot(double a, double b);

// np.interp(x, xp, fp) for a scalar x (numpy 1.21 arr_interp, default left/right).
double np_interp(double x, const double* xp, const double* fp, long n);
// the same with strided fp (fp[i * stride])
double np_interp_strided(double x, const double* xp, const double* fp, long stride, long n);

// f"{v:.9g}" (finite: snprintf; NaN always "nan" as Python writes it)
std::string fmt_g9(double v);
// f"{v:.Nf}"
std::string fmt_f(double v, int digits);

}  // namespace x500

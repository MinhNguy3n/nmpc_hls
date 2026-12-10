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

// np.linalg.norm of a 3-vector (sqrt(x.dot(x)), the dot by the machine's OpenBLAS ddot). x86-64 (the PC): plain
// sums (22 002 vectors equal). aarch64 (the KV260, the node's Python: the PYNQ venv's numpy 1.26.4 and also the
// system numpy 1.21.5): OpenBLAS's ARMv8 ddot fuses, = sqrt(fma(z, z, fma(y, y, x * x))) (22 002 board vectors
// equal, go-cpp-board 3.2). Chosen at build time (X500_NORM_FMA; default: on for aarch64); the vectors check it.
#ifndef X500_NORM_FMA
#if defined(__aarch64__)
#define X500_NORM_FMA 1
#else
#define X500_NORM_FMA 0
#endif
#endif
inline double np_norm3(double x, double y, double z) {
#if X500_NORM_FMA
  return std::sqrt(std::fma(z, z, std::fma(y, y, x * x)));
#else
  return std::sqrt(x * x + y * y + z * z);
#endif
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

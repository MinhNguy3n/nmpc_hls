#include "x500/pyarith.hpp"

#include <cstring>

namespace x500 {

// CPython 3.10 Modules/mathmodule.c vector_norm (n = 2), as math_hypot calls it with |a|, |b|.
static double vector_norm2(const double* vec, double max, bool found_nan) {
  const double T27 = 134217729.0;  // ldexp(1.0, 27) + 1.0
  double x, scale, oldcsum, csum = 1.0, frac1 = 0.0, frac2 = 0.0, frac3 = 0.0;
  double t, hi, lo, h;
  int max_e;
  const int n = 2;
  if (std::isinf(max)) return max;
  if (found_nan) return NAN;
  if (max == 0.0) return max;
  std::frexp(max, &max_e);
  if (max_e >= -1023) {
    scale = std::ldexp(1.0, -max_e);
    for (int i = 0; i < n; i++) {
      x = vec[i];
      x *= scale;
      t = x * T27;
      hi = t - (t - x);
      lo = x - hi;
      x = hi * hi;
      oldcsum = csum;
      csum += x;
      frac1 += (oldcsum - csum) + x;
      x = 2.0 * hi * lo;
      oldcsum = csum;
      csum += x;
      frac2 += (oldcsum - csum) + x;
      frac3 += lo * lo;
    }
    h = std::sqrt(csum - 1.0 + (frac1 + frac2 + frac3));
    x = h;
    t = x * T27;
    hi = t - (t - x);
    lo = x - hi;
    x = -hi * hi;
    oldcsum = csum;
    csum += x;
    frac1 += (oldcsum - csum) + x;
    x = -2.0 * hi * lo;
    oldcsum = csum;
    csum += x;
    frac2 += (oldcsum - csum) + x;
    x = -lo * lo;
    oldcsum = csum;
    csum += x;
    frac3 += (oldcsum - csum) + x;
    x = csum - 1.0 + (frac1 + frac2 + frac3);
    return (h + x / (2.0 * h)) / scale;
  }
  for (int i = 0; i < n; i++) {
    x = vec[i];
    x /= max;
    x = x * x;
    oldcsum = csum;
    csum += x;
    frac1 += (oldcsum - csum) + x;
  }
  return max * std::sqrt(csum - 1.0 + frac1);
}

double py_hypot(double a, double b) {
  double v[2] = {std::fabs(a), std::fabs(b)};
  double max = 0.0;
  bool found_nan = false;
  for (double x : v) {
    found_nan |= std::isnan(x);
    if (x > max) max = x;
  }
  return vector_norm2(v, max, found_nan);
}

// numpy/core/src/multiarray/compiled_base.c binary_search_with_guess
static long binary_search_with_guess(double key, const double* arr, long len, long guess) {
  const long LIKELY_IN_CACHE_SIZE = 8;
  long imin = 0, imax = len;
  if (key > arr[len - 1]) return len;
  if (key < arr[0]) return -1;
  if (len <= 4) {
    long i;
    for (i = 1; i < len && key >= arr[i]; ++i) {
    }
    return i - 1;
  }
  if (guess > len - 3) guess = len - 3;
  if (guess < 1) guess = 1;
  if (key < arr[guess]) {
    if (key < arr[guess - 1]) {
      imax = guess - 1;
      if (guess > LIKELY_IN_CACHE_SIZE && key >= arr[guess - LIKELY_IN_CACHE_SIZE]) imin = guess - LIKELY_IN_CACHE_SIZE;
    } else {
      return guess - 1;
    }
  } else {
    if (key < arr[guess + 1]) return guess;
    if (key < arr[guess + 2]) return guess + 1;
    imin = guess + 2;
    if (guess < len - LIKELY_IN_CACHE_SIZE - 1 && key < arr[guess + LIKELY_IN_CACHE_SIZE])
      imax = guess + LIKELY_IN_CACHE_SIZE;
  }
  while (imin < imax) {
    const long imid = imin + ((imax - imin) >> 1);
    if (key >= arr[imid])
      imin = imid + 1;
    else
      imax = imid;
  }
  return imin - 1;
}

double np_interp_strided(double x_val, const double* dx, const double* fp, long stride, long lenxp) {
  auto dy = [&](long i) { return fp[i * stride]; };
  const double lval = dy(0), rval = dy(lenxp - 1);
  if (lenxp == 1) {
    const double xp_val = dx[0], fp_val = dy(0);
    return (x_val < xp_val) ? lval : ((x_val > xp_val) ? rval : fp_val);
  }
  if (std::isnan(x_val)) return x_val;
  const long j = binary_search_with_guess(x_val, dx, lenxp, 0);
  if (j == -1) return lval;
  if (j == lenxp) return rval;
  if (j == lenxp - 1) return dy(j);
  if (dx[j] == x_val) return dy(j);
  const double slope = (dy(j + 1) - dy(j)) / (dx[j + 1] - dx[j]);
  double r = slope * (x_val - dx[j]) + dy(j);
  if (std::isnan(r)) {
    r = slope * (x_val - dx[j + 1]) + dy(j + 1);
    if (std::isnan(r) && dy(j) == dy(j + 1)) r = dy(j);
  }
  return r;
}

double np_interp(double x, const double* xp, const double* fp, long n) { return np_interp_strided(x, xp, fp, 1, n); }

std::string fmt_g9(double v) {
  if (std::isnan(v)) return "nan";
  if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
  char b[40];
  std::snprintf(b, sizeof b, "%.9g", v);
  return b;
}

std::string fmt_f(double v, int digits) {
  if (std::isnan(v)) return "nan";
  if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
  char b[400];
  std::snprintf(b, sizeof b, "%.*f", digits, v);
  return b;
}

}  // namespace x500

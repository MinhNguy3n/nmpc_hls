#include "x500/model.hpp"

#include <cmath>

#include "x500/pyarith.hpp"

namespace x500 {

Consts::Consts(const Point& p) {
  V3 s = p.u_scale();
  s0 = s[0];
  s1 = s[1];
  s2 = s[2];
  kpxy = p.Kp_xy;
  kpz = p.Kp_z;
  kvxy = p.Kv_xy;
  kvz = p.Kv_z;
  kdxy = p.Kd_xy;
  kdz = p.Kd_z;
  amax = p.a_xy_max;
  adn = p.a_z_dn;
  aup = p.a_z_up;
  tau = p.tau_xy;
}

X12 deriv(const X12& x, double u0, double u1, double u2, const Consts& c) {
  const double x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3], x4 = x[4], x5 = x[5], x6 = x[6], x7 = x[7];
  const double x9 = x[9], x10 = x[10], x11 = x[11];
  const double vt0 = u0 + c.kpxy * (x9 - x0);
  const double vt1 = u1 + c.kpxy * (x10 - x1);
  const double vt2 = u2 + c.kpz * (x11 - x2);
  double a0 = c.kvxy * (vt0 - x3) - c.kdxy * x6;
  double a1 = c.kvxy * (vt1 - x4) - c.kdxy * x7;
  double a2 = c.kvz * (vt2 - x5) - c.kdz * 0.0;
  const double n = py_hypot(a0, a1);
  if (n > c.amax) {
    const double f = c.amax / n;
    a0 = a0 * f;
    a1 = a1 * f;
  }
  a2 = py_min(py_max(a2, -c.adn), c.aup);
  return {x3, x4, x5, x6, x7, a2, (a0 - x6) / c.tau, (a1 - x7) / c.tau, 0.0, u0, u1, u2};
}

X12 rk4(const X12& x, double u0, double u1, double u2, const Consts& c, double h, bool zero_psp) {
  const double h2 = h / 2, h6 = h / 6;
  X12 a = deriv(x, u0, u1, u2, c);
  if (zero_psp) a[9] = a[10] = a[11] = 0.0;
  X12 y;
  for (int i = 0; i < 12; i++) y[i] = x[i] + h2 * a[i];
  X12 b = deriv(y, u0, u1, u2, c);
  if (zero_psp) b[9] = b[10] = b[11] = 0.0;
  for (int i = 0; i < 12; i++) y[i] = x[i] + h2 * b[i];
  X12 d = deriv(y, u0, u1, u2, c);
  if (zero_psp) d[9] = d[10] = d[11] = 0.0;
  for (int i = 0; i < 12; i++) y[i] = x[i] + h * d[i];
  X12 e = deriv(y, u0, u1, u2, c);
  if (zero_psp) e[9] = e[10] = e[11] = 0.0;
  X12 out;
  for (int i = 0; i < 12; i++) out[i] = x[i] + h6 * (((a[i] + 2 * b[i]) + 2 * d[i]) + e[i]);
  return out;
}

std::vector<double> solver_rollout(const X12& x0, const double* useq, const Consts& c, double ts) {
  std::vector<double> out((NH + 1) * 12);
  X12 x = x0;
  for (int j = 0; j < 12; j++) out[j] = x[j];
  for (int i = 0; i < NH; i++) {
    x = rk4(x, useq[3 * i] * c.s0, useq[3 * i + 1] * c.s1, useq[3 * i + 2] * c.s2, c, ts, false);
    for (int j = 0; j < 12; j++) out[(i + 1) * 12 + j] = x[j];
  }
  return out;
}

X12 propagate(const X12& x0, double t0, double t1, const SpAt& sp_at, const Consts& c) {
  X12 x = x0;
  if (t1 <= t0) return x;
  const long n = std::max(1L, static_cast<long>(std::ceil((t1 - t0) / 0.01 - 1e-9)));
  const double h = (t1 - t0) / static_cast<double>(n);
  double p_sp[3], v_sp[3];
  for (long k = 0; k < n; k++) {
    sp_at(t0 + static_cast<double>(k) * h, p_sp, v_sp);
    x[9] = p_sp[0];
    x[10] = p_sp[1];
    x[11] = p_sp[2];
    const double v0 = nan_to_num(v_sp[0]), v1 = nan_to_num(v_sp[1]), v2 = nan_to_num(v_sp[2]);
    x = rk4(x, (v0 / c.s0) * c.s0, (v1 / c.s1) * c.s1, (v2 / c.s2) * c.s2, c, h, true);
  }
  return x;
}

}  // namespace x500

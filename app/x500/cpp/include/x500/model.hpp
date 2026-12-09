// The PX4CL solver form (app/x500/px4cl_fast.py, bit for bit): derivative, RK4, the plan rollout and N2b's
// propagation; and the model point constants (params/px4cl_points/<point>.json, via the flat config).
#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace x500 {

constexpr int NH = 25, NU = 3, NX = 12;
constexpr double TS = 0.05;

using X12 = std::array<double, 12>;
using V3 = std::array<double, 3>;

struct Point {
  std::string name = "x500_est_h0";
  double Kp_xy = 0.95, Kv_xy = 1.8, Kd_xy = 0.2, Kp_z = 1.0, Kv_z = 4.0, Kd_z = 0.0;
  double tau_xy = 0.2848, a_xy_max = 9.81, a_z_up = 4.0, a_z_dn = 3.0;
  double v_xy_box = 0.7778, v_z_box = 0.3, v_valid_xy = 1.1, v_valid_z = 0.2;
  // derived as px4cl_model.use_point: U_SCALE = [v_xy_box, v_xy_box, v_z_box] / 100.0
  V3 u_scale() const { return {v_xy_box / 100.0, v_xy_box / 100.0, v_z_box / 100.0}; }
};

// px4cl_fast._consts()
struct Consts {
  double s0, s1, s2, kpxy, kpz, kvxy, kvz, kdxy, kdz, amax, adn, aup, tau;
  explicit Consts(const Point& p);
};

X12 deriv(const X12& x, double u0, double u1, double u2, const Consts& c);
X12 rk4(const X12& x, double u0, double u1, double u2, const Consts& c, double h, bool zero_psp);

// px4cl_fast.solver_rollout: (NH + 1) x 12 states, row-major
std::vector<double> solver_rollout(const X12& x0, const double* useq_norm /* NH x 3 */, const Consts& c,
                                   double ts = TS);

// px4cl_fast.propagate: sp_at(t, p_sp[3], v_sp[3])
using SpAt = std::function<void(double, double*, double*)>;
X12 propagate(const X12& x0, double t0, double t1, const SpAt& sp_at, const Consts& c);

}  // namespace x500

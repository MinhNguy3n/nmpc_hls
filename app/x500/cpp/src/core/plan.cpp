#include "x500/plan.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <stdexcept>

#include "x500/pyarith.hpp"

namespace x500 {

void Plan::make_tables(const V3& s) {
  for (int i = 0; i <= NH; i++)
    for (int j = 0; j < 3; j++) ps[i * 3 + j] = states[i * 12 + 9 + j];
  for (int i = 0; i < NH; i++)
    for (int j = 0; j < 3; j++) vs[i * 3 + j] = useq[i * 3 + j] * s[j];
}

void Plan::setpoint(double t, double p[3], double v[3]) const {
  double s = (t - t_apply) / TS;
  s = py_min(py_max(s, 0.0), NH - 1e-9);
  const long i = static_cast<long>(std::floor(s));
  const double a = s - static_cast<double>(i);
  const double b = 1 - a;
  const double* p0 = ps + i * 3;
  const double* p1 = ps + (i + 1) * 3;
  for (int j = 0; j < 3; j++) p[j] = b * p0[j] + a * p1[j];
  for (int j = 0; j < 3; j++) v[j] = vs[i * 3 + j];
}

Diag diagnostics(const double* useq, const std::vector<double>& st, const Point& pt) {
  const V3 s = pt.u_scale();
  const double A_ENV = 9.81 * std::tan(radians(10.0));
  double a[NH + 1];
  for (int i = 0; i <= NH; i++) a[i] = std::hypot(st[i * 12 + 6], st[i * 12 + 7]);  // np.hypot -> libm
  long over = 0;
  for (int i = 0; i < NH; i++) {
    const double v0 = useq[i * 3] * s[0], v1 = useq[i * 3 + 1] * s[1], v2 = useq[i * 3 + 2] * s[2];
    if ((std::hypot(v0, v1) > pt.v_valid_xy) | (std::fabs(v2) > pt.v_valid_z)) over++;
  }
  // numpy min/max: NaN propagates
  double mn = a[0], mx = a[0];
  bool nan = std::isnan(a[0]);
  long over_tilt = 0;
  for (int i = 0; i <= NH; i++) {
    if (std::isnan(a[i])) nan = true;
    if (a[i] < mn) mn = a[i];
    if (a[i] > mx) mx = a[i];
    if (a[i] > A_ENV) over_tilt++;
  }
  if (nan) mn = mx = NAN;
  Diag d;
  d.infeasible_stage_frac = static_cast<double>(over) / 25.0;
  d.w_min = mn;
  d.w_max = mx;
  d.pred_over_tilt = static_cast<double>(over_tilt);
  d.pred_max_tilt_deg = degrees(std::atan(mx / 9.81));
  return d;
}

X12 n2b_state(double t_meas, double t_apply, const std::vector<double>& ot, const std::vector<double>& op,
              const std::vector<double>& ov, const std::vector<double>& at, const std::vector<double>& aa,
              const std::vector<double>& sp_t, const std::vector<double>& sp_p, const std::vector<double>& sp_v,
              const Consts& c) {
  const long no = static_cast<long>(ot.size()), na = static_cast<long>(at.size());
  const long last = static_cast<long>(sp_t.size()) - 1;
  auto sp_at = [&](double t, double* p, double* v) {
    // bisect.bisect_right(tl, t) - 1, clipped to [0, last]
    long j = static_cast<long>(std::upper_bound(sp_t.begin(), sp_t.end(), t) - sp_t.begin()) - 1;
    j = std::min(std::max(j, 0L), last);
    for (int i = 0; i < 3; i++) {
      p[i] = sp_p[j * 3 + i];
      v[i] = sp_v[j * 3 + i];
    }
  };
  const double te = t_meas - L_PX4;
  double a[3];
  for (int i = 0; i < 3; i++) a[i] = np_interp_strided(t_meas, at.data(), aa.data() + i, 3, na);
  X12 x0;
  for (int i = 0; i < 3; i++) x0[i] = np_interp_strided(te, ot.data(), op.data() + i, 3, no);
  for (int i = 0; i < 3; i++) x0[3 + i] = np_interp_strided(te, ot.data(), ov.data() + i, 3, no);
  x0[6] = a[0];
  x0[7] = a[1];
  x0[8] = 0.0;
  double p[3], v[3];
  sp_at(te, p, v);
  x0[9] = p[0];
  x0[10] = p[1];
  x0[11] = p[2];
  X12 x = propagate(x0, te, t_apply, sp_at, c);
  x[8] = 0.0;
  return x;
}

std::string request_text(long seed_or_0, const double* x, const double* xref, const double* u_curr,
                         const double* warm) {
  std::string s;
  s.reserve(8192);
  s += fmt_g9(static_cast<double>(seed_or_0));
  auto add = [&](const double* v, int n) {
    for (int i = 0; i < n; i++) {
      s += ' ';
      s += fmt_g9(v[i]);
    }
  };
  add(x, NX);
  add(xref, NH * NX);
  add(u_curr, NU);
  add(warm, NH * NU);
  s += '\n';
  return s;
}

bool parse_reply_line(const std::string& ln, Reply& rep) {
  // key, *vals = ln.split() or [""]
  std::vector<std::string> tok;
  {
    std::istringstream is(ln);
    std::string w;
    while (is >> w) tok.push_back(w);
  }
  const std::string key = tok.empty() ? "" : tok[0];
  if (key == "end") return true;
  if (key == "error") {
    rep.error = ln;
    throw std::runtime_error("server: " + ln);
  }
  auto vals = [&](std::vector<double>& out) {
    out.clear();
    for (size_t i = 1; i < tok.size(); i++) out.push_back(std::strtod(tok[i].c_str(), nullptr));
  };
  std::vector<double> v;
  if (key == "u") {
    vals(v);
    if (v.size() != NH * NU) throw std::runtime_error("reply u has " + std::to_string(v.size()) + " values");
    std::copy(v.begin(), v.end(), rep.useq);
    rep.has_u = true;
  } else if (key == "Jrecomputed") {
    vals(v);
    rep.J = v.at(0);
    rep.has_J = true;
  } else if (key == "t_compute_us") {
    vals(v);
    rep.t_compute_us = v.at(0);
  } else if (key == "t_hw_us") {
    vals(v);
    rep.t_hw_us = v.at(0);
  } else if (key == "t_srv") {
    vals(v);
    if (v.size() >= 2) {
      rep.t_srv[0] = v[0];
      rep.t_srv[1] = v[1];
    }
  }
  return false;
}

}  // namespace x500

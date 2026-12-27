#include "x500/vehicle.hpp"

#include <cstdio>
#include <cstdlib>
#include <stdexcept>

namespace x500 {

// ------------------------------------------------------------------------------------------------ references.py
namespace ref {
Id id_of(const std::string& name) {
  if (name == "R1") return R1;
  if (name == "R2") return R2;
  if (name == "R3") return R3;
  throw std::invalid_argument("unknown reference " + name);
}

// references._circle: R1 and R2 use the module constants (unchanged), R3 its own
static double radius_of(Id r) { return r == R3 ? RADIUS_R3 : RADIUS; }
static double omega_of(Id r) { return r == R3 ? OMEGA_R3 : OMEGA; }

static double tclip(double t) { return py_min(py_max(t, 0.0), DURATION); }

static void z_of(Id r, double tc, double& z, double& zd) {
  if (r != R2) {
    z = Z_R1;
    zd = 0.0;
    return;
  }
  const double rate = (Z1_R2 - Z0_R2) / DURATION;
  z = Z0_R2 + rate * tc;
  zd = rate;
}

V3 ref_p(Id r, double t) {
  const double radius = radius_of(r), omega = omega_of(r);
  const double tc = tclip(t);
  const double a = omega * tc;
  double z, zd;
  z_of(r, tc, z, zd);
  return {radius * std::cos(a), radius * std::sin(a), z};
}

double ref_yaw(Id r, double t) {
  const double tc = tclip(t);
  const double a = omega_of(r) * tc;
  return a + PI / 2;
}

V3 ref_v(Id r, double t) {
  const double radius = radius_of(r), omega = omega_of(r);
  const double tc = tclip(t);
  const bool moving = 0.0 <= t && t <= DURATION;
  const double a = omega * tc;
  double z, zd;
  z_of(r, tc, z, zd);
  if (!moving) return {0.0, 0.0, 0.0};
  return {-radius * omega * std::sin(a), radius * omega * std::cos(a), zd};
}
}  // namespace ref

// ------------------------------------------------------------------------------------------------ state_bridge.py
static const double TL[3][3] = {{0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, -1.0}};
static const double FL[3][3] = {{1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}};

static void mm3(const double A[3][3], const double B[3][3], double C[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) C[i][j] = 0.0 + A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
}

static void mv3(const double A[3][3], const double v[3], double out[3]) {
  for (int i = 0; i < 3; i++) out[i] = 0.0 + A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2];
}

V3 t_times(const double v[3]) {
  double o[3];
  mv3(TL, v, o);
  return {o[0], o[1], o[2]};
}

static void quat_to_rot(const double q[4], double R[3][3]) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  const double n = std::sqrt(w * w + x * x + y * y + z * z);
  w = w / n;
  x = x / n;
  y = y / n;
  z = z / n;
  R[0][0] = 1 - 2 * (y * y + z * z);
  R[0][1] = 2 * (x * y - w * z);
  R[0][2] = 2 * (x * z + w * y);
  R[1][0] = 2 * (x * y + w * z);
  R[1][1] = 1 - 2 * (x * x + z * z);
  R[1][2] = 2 * (y * z - w * x);
  R[2][0] = 2 * (x * z - w * y);
  R[2][1] = 2 * (y * z + w * x);
  R[2][2] = 1 - 2 * (x * x + y * y);
}

const char* const REFUSED_BODY_FRAME =
    "velocity_frame 3 (body FRD) refused by the C++ node: the Python node's numpy R @ v cannot be reproduced bit for bit";

State odometry_lean(const OdomIn& m, YawUnwrapper& unwrap) {
  State s;
  s.t_us = m.timestamp;
  s.t_sample_us = m.timestamp_sample;
  if (m.pose_frame != POSE_FRAME_NED) {
    s.reason = "pose_frame " + std::to_string(m.pose_frame) + " not NED";
    return s;
  }
  bool finite = true;
  for (double v : m.position) finite = finite && std::isfinite(v);
  for (double v : m.q) finite = finite && std::isfinite(v);
  for (double v : m.velocity) finite = finite && std::isfinite(v);
  for (double v : m.angular_velocity) finite = finite && std::isfinite(v);
  if (m.velocity_frame == VEL_FRAME_BODY_FRD) {
    // go-cpp-board 2.2: the Python node's body-frame path is T @ (R @ v) by numpy matmul, i.e. OpenBLAS dgemv, whose
    // rounding depends on the CPU's kernel (on the PC it matches neither plain sums nor an FMA chain: cpp_vectors.py
    // kind 11). Not reproducible bit for bit, so refused: the state is invalid (the supervisor's "invalid bridge
    // state" stop in flight; no takeoff in preflight). PX4 v1.17 publishes NED.
    s.reason = REFUSED_BODY_FRAME;
    return s;
  }
  if (m.velocity_frame != VEL_FRAME_NED) {
    // odometry_to_state: the non-finite check comes first, then the frame
    s.reason = finite ? "velocity_frame " + std::to_string(m.velocity_frame) + " unsupported" : "non-finite odometry field";
    return s;
  }
  if (!finite) {
    s.reason = "non-finite odometry field";
    return s;
  }
  double R[3][3], TR[3][3], Re[3][3];
  quat_to_rot(m.q, R);
  mm3(TL, R, TR);
  mm3(TR, FL, Re);
  const double theta = std::asin(py_max(-1.0, py_min(1.0, -Re[2][0])));
  const double phi = std::atan2(Re[2][1], Re[2][2]);
  const double psi = std::atan2(Re[1][0], Re[0][0]);
  if (std::fabs(std::cos(theta)) < COS_THETA_MIN) {
    s.reason = "Euler singularity (|cos theta| < 1e-3)";
    return s;
  }
  const double psi_u = unwrap(psi);
  mv3(TL, m.position, s.pos);
  mv3(TL, m.velocity, s.vel);
  s.ang[0] = phi;
  s.ang[1] = theta;
  s.ang[2] = psi_u;
  s.valid = true;
  return s;
}

void setpoint_to_ned_lean(const double p_enu[3], const double v_enu[3], double yaw_enu, double p[3], double v[3],
                          double& yaw) {
  mv3(TL, p_enu, p);
  mv3(TL, v_enu, v);
  yaw = wrap_pi(PI / 2 - yaw_enu);
}

// ------------------------------------------------------------------------------------------------ supervisor.py
namespace sv {
const Net NETS[6] = {{"east", 0, +1, ref::AX1},    {"west", 0, -1, -ref::AX0},   {"north", 1, +1, ref::AY1},
                     {"south", 1, -1, -ref::AY0},  {"ceiling", 2, +1, ref::NET_H}, {"floor", 2, -1, 0.0}};

double tilt_deg(double phi, double theta) {
  return degrees(std::acos(py_max(-1.0, py_min(1.0, std::cos(phi) * std::cos(theta)))));
}

std::vector<std::string> net_contact(const double p[3]) {
  std::vector<std::string> out;
  for (const auto& n : NETS) {
    if (std::string(n.face) != "floor" && n.xnet - n.sg * p[n.ax] < R_DRONE) out.push_back(n.face);
  }
  return out;
}
}  // namespace sv

void Supervisor::fail(double t, const std::string& kind, const std::string& detail) {
  bool found = false;
  for (auto& kv : counts)
    if (kv.first == kind) {
      kv.second += 1;
      found = true;
    }
  if (!found) counts.push_back({kind, 1});
  if (!failed) {
    failed = true;
    fail_t = t;
    reasons.push_back(kind + ": " + detail + " at t=" + fmt_f(t, 3));
  }
}

std::string Supervisor::check_lean(double t, const std::string& phase, const double* x9, bool valid, double mocap_age,
                                   double odom_age) {
  using namespace sv;
  if (phase == "takeoff" || phase == "hover_start" || phase == "active" || phase == "hold_end") {
    if (!valid)
      fail(t, "stale", "invalid bridge state");
    else if (mocap_age > T_FRESH)
      fail(t, "stale", "mocap age " + fmt_f(mocap_age, 3) + " s > " + py_repr(T_FRESH));
    else if (odom_age > T_ODOM)
      fail(t, "stale", "odometry age " + fmt_f(odom_age, 3) + " s > " + py_repr(T_ODOM));
  }
  if ((phase == "hover_start" || phase == "active") && valid) {
    // float(min([...])): Python's min of a list keeps the first, replaced by any strictly smaller item
    const double items[6] = {x9[0] - ref::FX0, ref::FX1 - x9[0], x9[1] - ref::FY0,
                             ref::FY1 - x9[1], x9[2] - ref::FZ0, ref::FZ1 - x9[2]};
    double m = items[0];
    for (int i = 1; i < 6; i++)
      if (items[i] < m) m = items[i];
    const double tl = tilt_deg(x9[3], x9[4]);
    min_fence_margin = py_min(min_fence_margin, m);
    max_tilt_deg = py_max(max_tilt_deg, tl);
    if (m < 0) fail(t, "geofence", "margin " + fmt_f(m, 3) + " m");
    double sm[6];
    for (int i = 0; i < 6; i++) {
      const Net& n = NETS[i];
      const double v_out = py_max(n.sg * x9[6 + n.ax], 0.0);
      sm[i] = (n.xnet - R_DRONE) - (n.sg * x9[n.ax] + (n.ax == 2 ? K_B_Z : K_B_XY) * v_out + SAFETY_MARGIN);
    }
    int face = 0;  // min(sm, key=sm.get): the first minimal face
    for (int i = 1; i < 6; i++)
      if (sm[i] < sm[face]) face = i;
    min_safety_margin = py_min(min_safety_margin, sm[face]);
    if (sm[face] <= 0)
      fail(t, "safety", std::string("predicted stop at the ") + NETS[face].face + " net (margin " + fmt_f(sm[face], 3) +
                            " m)");
    if (tl > TILT_ENVELOPE_DEG) fail(t, "tilt", fmt_f(tl, 2) + " deg > " + py_repr(TILT_ENVELOPE_DEG));
  }
  if (!failed) return "ok";
  return (t - *fail_t < HOLD_S) ? "hold" : "land";
}

std::string py_repr(double v) {
  if (std::isnan(v)) return "nan";
  if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
  if (v == 0.0) return std::signbit(v) ? "-0.0" : "0.0";
  char buf[64];
  int prec = 1;
  for (; prec <= 17; prec++) {
    std::snprintf(buf, sizeof buf, "%.*e", prec - 1, v);
    if (std::strtod(buf, nullptr) == v) break;
  }
  // buf = [-]d.ddde[+-]XX : digits and decimal exponent
  std::string s(buf);
  const bool neg = s[0] == '-';
  if (neg) s = s.substr(1);
  const size_t epos = s.find('e');
  std::string mant = s.substr(0, epos);
  const int exp10 = std::atoi(s.c_str() + epos + 1);
  std::string digits;
  for (char c : mant)
    if (c != '.') digits += c;
  while (digits.size() > 1 && digits.back() == '0') digits.pop_back();
  const int decpt = exp10 + 1;  // position of the decimal point after the first digits
  std::string out;
  if (decpt > -4 && decpt <= 16) {  // repr's fixed notation range (float_repr_style 'short')
    if (decpt <= 0) {
      out = "0." + std::string(-decpt, '0') + digits;
    } else if (decpt >= static_cast<int>(digits.size())) {
      out = digits + std::string(decpt - digits.size(), '0') + ".0";
    } else {
      out = digits.substr(0, decpt) + "." + digits.substr(decpt);
    }
  } else {
    out = digits.substr(0, 1);
    if (digits.size() > 1) out += "." + digits.substr(1);
    char e[16];
    std::snprintf(e, sizeof e, "e%c%02d", exp10 < 0 ? '-' : '+', std::abs(exp10));
    out += e;
  }
  return neg ? "-" + out : out;
}

}  // namespace x500

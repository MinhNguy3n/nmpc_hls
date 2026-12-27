// references.py, state_bridge.py (the lean path), supervisor.py (check_lean) and link_stress.StaleGuard, bit for bit.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "x500/model.hpp"
#include "x500/pyarith.hpp"

namespace x500 {

// ------------------------------------------------------------------------------------------------ references.py
namespace ref {
constexpr double RADIUS = 2.0, LAP_S = 20.0, Z_R1 = 1.5, Z0_R2 = 1.0, Z1_R2 = 2.5;
constexpr double OMEGA = 2 * PI / LAP_S;   // 2 * math.pi / LAP_S
constexpr double DURATION = 2 * LAP_S;     // LAPS * LAP_S (int * float)
// R3 (NMPC 2027): radius 0.43 m at 0.75 m/s about the same centre, z = Z_R1, the same run length
constexpr double RADIUS_R3 = 0.43, SPEED_R3 = 0.75;
constexpr double OMEGA_R3 = SPEED_R3 / RADIUS_R3;  // SPEED_R3 / RADIUS_R3
enum Id : int { R1 = 0, R2 = 1, R3 = 2 };
// arena and fence (REF.ARENA, REF.FENCE)
constexpr double AX0 = -3.5, AX1 = 3.5, AY0 = -4.0, AY1 = 4.0, NET_H = 5.0, FENCE_MARGIN = 1.0;
constexpr double FX0 = AX0 + FENCE_MARGIN, FX1 = AX1 - FENCE_MARGIN, FY0 = AY0 + FENCE_MARGIN, FY1 = AY1 - FENCE_MARGIN;
constexpr double FZ0 = 0.5, FZ1 = 3.0;

Id id_of(const std::string& name);    // throws on an unknown name
V3 ref_p(Id r, double t);
double ref_yaw(Id r, double t);       // yaw_mode tangent
V3 ref_v(Id r, double t);             // ref_at(...).v
}  // namespace ref

// ------------------------------------------------------------------------------------------------ state_bridge.py
constexpr int POSE_FRAME_NED = 1, VEL_FRAME_NED = 1, VEL_FRAME_BODY_FRD = 3;
constexpr double COS_THETA_MIN = 1e-3;

struct YawUnwrapper {
  bool has = false;
  double last = 0.0;
  double operator()(double psi) {
    if (!has) {
      has = true;
      last = psi;
    } else {
      last = last + wrap_pi(psi - last);
    }
    return last;
  }
};

// The fields of a VehicleOdometry as the node sees them (float32 values as doubles; timestamps in us)
struct OdomIn {
  uint64_t timestamp = 0, timestamp_sample = 0;
  int pose_frame = 1, velocity_frame = 1;
  double position[3] = {}, q[4] = {}, velocity[3] = {}, angular_velocity[3] = {};
};

// LeanState / BridgeState: what the node uses (no Euler-angle rates: no output of the node uses them)
struct State {
  bool valid = false;
  std::string reason;
  uint64_t t_us = 0, t_sample_us = 0;
  double pos[3] = {NAN, NAN, NAN}, ang[3] = {NAN, NAN, NAN}, vel[3] = {NAN, NAN, NAN};
};

State odometry_lean(const OdomIn& m, YawUnwrapper& unwrap);
extern const char* const REFUSED_BODY_FRAME;  // the reason of a refused body-frame velocity (velocity_frame 3)
// setpoint_to_ned_lean
void setpoint_to_ned_lean(const double p_enu[3], const double v_enu[3], double yaw_enu, double p[3], double v[3],
                          double& yaw);
// B.T @ v as numpy evaluates it for the lpos acceleration (NED -> ENU)
V3 t_times(const double v[3]);

// ------------------------------------------------------------------------------------------------ supervisor.py
namespace sv {
constexpr double TILT_ENVELOPE_DEG = 10.0, T_FRESH = 0.1, T_ODOM = 0.1, HOLD_S = 2.0, K_B_XY = 0.92, K_B_Z = 0.92;
constexpr double R_DRONE = 0.38, SAFETY_MARGIN = 0.10;
struct Net {
  const char* face;
  int ax, sg;
  double xnet;
};
// NETS in insertion order: east, west, north, south, ceiling, floor
extern const Net NETS[6];
double tilt_deg(double phi, double theta);
std::vector<std::string> net_contact(const double p[3]);
}  // namespace sv

struct Supervisor {
  bool failed = false;
  std::vector<std::string> reasons;
  std::optional<double> fail_t;
  double min_fence_margin = INFINITY, min_safety_margin = INFINITY, max_tilt_deg = 0.0;
  // counts in Python's dict order
  std::vector<std::pair<std::string, long>> counts = {{"geofence", 0}, {"tilt", 0}, {"stale", 0}, {"deadline", 0},
                                                      {"safety", 0}};
  void fail(double t, const std::string& kind, const std::string& detail);
  // x9 = (p, phi theta psi, v); nullptr when not valid
  std::string check_lean(double t, const std::string& phase, const double* x9, bool valid, double mocap_age,
                         double odom_age);
  void deadline_missed(double t, const std::string& detail) { fail(t, "deadline", detail); }
};

// link_stress.StaleGuard
struct StaleGuard {
  double odom_s = 0.030, acc_s = 0.080;
  long ticks = 3;
  long run = 0;
  long c_odom = 0, c_acc = 0, c_consec_max = 0;
  void update(double odom_age, double acc_age, bool use_acc, bool& so, bool& sa, bool& trip) {
    so = odom_age > odom_s;
    sa = use_acc && acc_age > acc_s;
    if (so || sa) {
      run += 1;
      c_odom += so ? 1 : 0;
      c_acc += sa ? 1 : 0;
      c_consec_max = run > c_consec_max ? run : c_consec_max;  // max(c, run): run if run > c
    } else {
      run = 0;
    }
    trip = run >= ticks;
  }
};

// Python's repr() of a float (shortest round trip; "0.1", "10.0", "1e-05")
std::string py_repr(double v);

}  // namespace x500

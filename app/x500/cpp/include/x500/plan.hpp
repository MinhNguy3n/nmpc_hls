// planner_cl.py (Plan, lean_tables, setpoint_lean, PlanSequencer, diagnostics), state_est.py (n2b_state,
// sp_from_log) and hil_link.py's request/reply text, bit for bit.
#pragma once

#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "x500/model.hpp"

namespace x500 {

struct Plan {
  long k = 0;
  double t_apply = 0.0;
  std::vector<double> states;  // (NH + 1) x 12
  double useq[NH * NU] = {};   // normalized
  double J = 0.0;
  double ps[(NH + 1) * 3] = {};  // lean_tables: states[:, 9:12]
  double vs[NH * 3] = {};        //              useq * U_SCALE (elementwise)
  void make_tables(const V3& u_scale);
  // setpoint_lean (= Plan.setpoint): p_sp, v_sp; the yaw is NaN (the node passes the reference's through)
  void setpoint(double t, double p[3], double v[3]) const;
};

struct Sequencer {
  double u_curr[NU] = {};
  double warm[NH * NU] = {};
  void update(const double* useq) {
    for (int j = 0; j < NU; j++) u_curr[j] = useq[j];
    for (int i = 0; i < NH - 1; i++)
      for (int j = 0; j < NU; j++) warm[i * NU + j] = useq[(i + 1) * NU + j];
    for (int j = 0; j < NU; j++) warm[(NH - 1) * NU + j] = useq[(NH - 1) * NU + j];
  }
};

struct Diag {
  double infeasible_stage_frac, w_min, w_max, pred_over_tilt, pred_max_tilt_deg;
};
Diag diagnostics(const double* useq, const std::vector<double>& states, const Point& pt);

// state_est.n2b_state with sp_from_log (setpoint times, p rows, v rows)
constexpr double L_PX4 = 0.010;
X12 n2b_state(double t_meas, double t_apply, const std::vector<double>& odom_t, const std::vector<double>& odom_p,
              const std::vector<double>& odom_v, const std::vector<double>& acc_t, const std::vector<double>& acc,
              const std::vector<double>& sp_t, const std::vector<double>& sp_p, const std::vector<double>& sp_v,
              const Consts& c);

// hil_link.RemoteSolver.send's text: seed (first request) or 0, x(12), xref(NH x 12), u_curr(3), warm(NH x 3)
std::string request_text(long seed_or_0, const double* x, const double* xref, const double* u_curr, const double* warm);

struct Reply {
  bool ok = false;           // false: timed out (SolveTimeout)
  std::string error;         // "error ..." line from the server (RuntimeError in Python)
  double useq[NH * NU] = {};
  double J = NAN, t_compute_us = NAN, t_hw_us = NAN, t_srv[2] = {NAN, NAN};
  bool has_u = false, has_J = false;
};
// RemoteSolver._read_reply on complete lines: returns true at "end" (reply filled), false if more lines are needed
bool parse_reply_line(const std::string& line, Reply& rep);

}  // namespace x500

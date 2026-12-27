// NMPC 2027 (plan Task 4): the SQP backend. It answers the node's request line (plan.cpp request_text) with an input
// sequence from a generated acados solver (app/x500/nmpc27/ocp_px4cl.py export_node), by the per-request algorithm of
// app/x500/nmpc27/sqp_reference.py (the Python reference it is tested against, test_sqp_backend.py). Built only with
// -DX500_SQP=ON (CMakeLists.txt); no ROS.
#pragma once

#include <cmath>
#include <memory>
#include <string>

#include "x500/model.hpp"

namespace x500 {

struct SqpDiag {
  // timing of the solve itself (CLOCK_MONOTONIC, us): rti preparation, rti feedback (conv: NaN, total), total
  double t_prep_us = NAN, t_fb_us = NAN, t_total_us = NAN;
  int nlp_status = -1, sqp_iter = -1, qp_status = -1, qp_iter = -1;
  bool accepted = false, cold = false;  // cold: the guess was x0 / warm (first request or after a failure)
  // computed after the plan is handed over (diagnose()): not in this tick's result-ready time; a request queued while
  // it runs waits (t_diag_us)
  double res_stat = NAN, res_eq = NAN, cost = NAN;
  // max over nodes of the slack on the normalized constraints (dimensionless: |a_cmd,xy|^2 / a_sat^2 - 1, the z box
  // in half-widths, |v_xy|^2 / v_valid^2 - 1); NaN: the variant has no such constraint
  double slack_acc = NAN, slack_az = NAN, slack_v = NAN;
  double a_ratio0 = NAN;  // |a_cmd,xy| / a_sat at stage 0 of the plan (PX4CL solver form, before saturation)
  double t_diag_us = NAN;  // how long diagnose() took (it runs on the solver thread: a request queued meanwhile waits)
};

class SqpBackend {
 public:
  // variant "A" | "B"; conv: the converged arm (B only); weights: a set of nmpc27_gen.hpp (weights.json)
  SqpBackend(const std::string& variant, bool conv, const std::string& weights);
  ~SqpBackend();
  SqpBackend(const SqpBackend&) = delete;
  SqpBackend& operator=(const SqpBackend&) = delete;

  // One request line -> useq (NH x NU, normalized). Returns false if the solve was not accepted (no plan).
  bool solve(const std::string& request, double useq[NH * NU], SqpDiag& d);
  // The diagnostics of the last solve that need extra evaluations (residuals, cost, slacks): call after the plan has
  // been handed to the node, before the next solve.
  void diagnose(SqpDiag& d);
  const std::string& name() const { return name_; }

 private:
  struct Impl;
  std::unique_ptr<Impl> p_;
  std::string name_;
};

}  // namespace x500

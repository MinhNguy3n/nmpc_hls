// NMPC 2027 (plan Task 4): the SQP backend behind the solver link (--mode sqp). The tick's request line (the same
// text the remote PL server gets) is queued by send(); the solver thread's receive() solves it with SqpBackend and
// returns the reply in the server's format, so the charge, N2b, the reference start, the late-plan rule and every
// log of the core are reused unchanged. A solve that is not accepted returns no plan, as a timed-out request does:
// the core holds the previous plan, and the supervisor's miss rules apply.
// The SQP diagnostics go to the extra log "sqp" (one row per request, written after the core took the reply):
//   k, accepted, cold, nlp_status, sqp_iter, qp_status, qp_iter, t_prep_us, t_fb_us, t_total_us,
//   res_stat, res_eq, cost, slack_acc, slack_az, slack_v, a_ratio0, m_reply, t_diag_us
// (slacks: dimensionless violations of the normalized constraints, sqp_backend.hpp). diagnose() runs on the solver
// thread after the core stored the plan; t_diag_us shows how long a request arriving meanwhile would wait.
#pragma once

#include <deque>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "x500/solver_link.hpp"
#include "x500/sqp_backend.hpp"
#include "x500/tcp_link.hpp"  // mono_now

namespace x500 {

class SqpLink : public SolverLink {
 public:
  static constexpr int SQP_COLS = 19;
  // bounded: the node's bounded log chunks (20 rows/s for 120 s, + margin); the harness: unbounded
  SqpLink(const std::string& variant, bool conv, const std::string& weights, bool bounded)
      : be_(variant, conv, weights) {
    config_line = "sqp backend=sqp_" + variant + (conv ? "_conv" : "_rti") + " weights=" + weights;
    L_sqp.init("sqp", SQP_COLS, 20 * 120 + 64, bounded);
  }

  void send(const std::string& text) override {
    std::lock_guard<std::mutex> g(m_);
    t0_ = mono_now();
    q_.push_back(text);
  }

  Reply receive(double& m_reply) override {
    std::string text;
    {
      std::lock_guard<std::mutex> g(m_);
      if (q_.empty()) throw std::runtime_error("SqpLink: receive without a request");
      text = std::move(q_.front());
      q_.pop_front();
    }
    Reply rep;
    d_ = SqpDiag{};
    const bool ok = be_.solve(text, rep.useq, d_);
    m_reply = mono_now();
    m_reply_ = m_reply;
    if (!ok) {
      timeouts++;
      rep = Reply();
      rep.ok = false;
      return rep;
    }
    rep.ok = true;
    rep.has_u = true;
    rep.t_compute_us = d_.t_total_us;
    return rep;
  }

  double t0() const override {
    std::lock_guard<std::mutex> g(m_);
    return t0_;
  }

  void after_reply(long k) override {
    be_.diagnose(d_);
    L_sqp.add({static_cast<double>(k), d_.accepted ? 1.0 : 0.0, d_.cold ? 1.0 : 0.0,
               static_cast<double>(d_.nlp_status), static_cast<double>(d_.sqp_iter),
               static_cast<double>(d_.qp_status), static_cast<double>(d_.qp_iter), d_.t_prep_us, d_.t_fb_us,
               d_.t_total_us, d_.res_stat, d_.res_eq, d_.cost, d_.slack_acc, d_.slack_az, d_.slack_v, d_.a_ratio0,
               m_reply_, d_.t_diag_us});
  }

  std::vector<Log*> logs() override { return {&L_sqp}; }
  const std::string& backend_name() const { return be_.name(); }

  Log L_sqp;

 private:
  SqpBackend be_;
  mutable std::mutex m_;
  std::deque<std::string> q_;
  double t0_ = 0.0, m_reply_ = 0.0;
  SqpDiag d_;
};

}  // namespace x500

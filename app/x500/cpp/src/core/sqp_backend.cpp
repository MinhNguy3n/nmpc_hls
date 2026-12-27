// NMPC 2027 (plan Task 4): the SQP backend (sqp_backend.hpp). The algorithm, step for step, is
// app/x500/nmpc27/sqp_reference.py's SqpReference.solve (+ its diagnostics); test_sqp_backend.py checks the two
// against each other on the node's 19 replay cases.
#include "x500/sqp_backend.hpp"

#include <time.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_px4cl_A_rti.h"
#include "acados_solver_px4cl_B_conv.h"
#include "acados_solver_px4cl_B_rti.h"
#include "nmpc27_gen.hpp"

namespace x500 {
namespace {

static_assert(nmpc27::N == NH && nmpc27::NU == NU, "the generated OCP and the node disagree on the horizon or inputs");
constexpr int SX = nmpc27::NX;                                    // 15 OCP states
constexpr int N_FIELDS = 1 + NX + NH * NX + NU + NH * NU;         // request_text's numbers

double mono_us() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) * 1e6 + static_cast<double>(ts.tv_nsec) * 1e-3;
}

// One generated solver's entry points (the prefixed functions of acados_solver_<name>.h), behind void* capsules.
struct Api {
  const char* name;
  void* (*create_capsule)();
  int (*create)(void*);
  int (*solve)(void*);
  int (*reset)(void*);
  int (*free)(void*);
  int (*free_capsule)(void*);
  ocp_nlp_config* (*config)(void*);
  ocp_nlp_dims* (*dims)(void*);
  ocp_nlp_in* (*in)(void*);
  ocp_nlp_out* (*out)(void*);
  ocp_nlp_solver* (*solver)(void*);
  void* (*opts)(void*);
};

#define X500_SQP_API(P)                                                                             \
  Api {                                                                                             \
    #P, [] { return static_cast<void*>(P##_acados_create_capsule()); },                            \
        [](void* c) { return P##_acados_create(static_cast<P##_solver_capsule*>(c)); },             \
        [](void* c) { return P##_acados_solve(static_cast<P##_solver_capsule*>(c)); },              \
        [](void* c) { return P##_acados_reset(static_cast<P##_solver_capsule*>(c), 1, 0, 0, 0); },  \
        [](void* c) { return P##_acados_free(static_cast<P##_solver_capsule*>(c)); },               \
        [](void* c) { return P##_acados_free_capsule(static_cast<P##_solver_capsule*>(c)); },       \
        [](void* c) { return P##_acados_get_nlp_config(static_cast<P##_solver_capsule*>(c)); },     \
        [](void* c) { return P##_acados_get_nlp_dims(static_cast<P##_solver_capsule*>(c)); },       \
        [](void* c) { return P##_acados_get_nlp_in(static_cast<P##_solver_capsule*>(c)); },         \
        [](void* c) { return P##_acados_get_nlp_out(static_cast<P##_solver_capsule*>(c)); },        \
        [](void* c) { return P##_acados_get_nlp_solver(static_cast<P##_solver_capsule*>(c)); },     \
        [](void* c) { return P##_acados_get_nlp_opts(static_cast<P##_solver_capsule*>(c)); },       \
  }

const Api& api_for(const std::string& variant, bool conv) {
  static const Api a_rti = X500_SQP_API(px4cl_A_rti), b_rti = X500_SQP_API(px4cl_B_rti),
                   b_conv = X500_SQP_API(px4cl_B_conv);
  if (variant == "A" && !conv) return a_rti;
  if (variant == "B" && !conv) return b_rti;
  if (variant == "B" && conv) return b_conv;
  throw std::invalid_argument("SQP backend: variant " + variant + (conv ? " --conv" : "") +
                              " not built (A rti, B rti, B conv)");
}

}  // namespace

struct SqpBackend::Impl {
  const Api* api = nullptr;
  void* cap = nullptr;
  ocp_nlp_config* config = nullptr;
  ocp_nlp_dims* dims = nullptr;
  ocp_nlp_in* in = nullptr;
  ocp_nlp_out* out = nullptr;
  ocp_nlp_solver* solver = nullptr;
  void* opts = nullptr;
  bool conv = false, warm = false, failed = false;
  nmpc27::SlackLayout sl{};
  double x0[SX] = {};

  void set_x(int k, const double* v) { ocp_nlp_out_set(config, dims, out, in, k, "x", const_cast<double*>(v)); }
  void set_u(int k, const double* v) { ocp_nlp_out_set(config, dims, out, in, k, "u", const_cast<double*>(v)); }
  void get_x(int k, double* v) { ocp_nlp_out_get(config, dims, out, k, "x", v); }
  void get_u(int k, double* v) { ocp_nlp_out_get(config, dims, out, k, "u", v); }
};

SqpBackend::SqpBackend(const std::string& variant, bool conv, const std::string& weights) : p_(new Impl) {
  const Api& a = api_for(variant, conv);
  const nmpc27::WeightSet* w = nullptr;
  for (const auto& s : nmpc27::WEIGHTS)
    if (weights == s.name) w = &s;
  if (!w) throw std::invalid_argument("SQP backend: unknown weight set " + weights);
  Impl& m = *p_;
  m.api = &a;
  m.conv = conv;
  m.sl = variant == "B" ? nmpc27::SLACKS_B : nmpc27::SLACKS_A;
  m.cap = a.create_capsule();
  if (!m.cap || a.create(m.cap) != 0) throw std::runtime_error(std::string("SQP backend: cannot create ") + a.name);
  m.config = a.config(m.cap);
  m.dims = a.dims(m.cap);
  m.in = a.in(m.cap);
  m.out = a.out(m.cap);
  m.solver = a.solver(m.cap);
  m.opts = a.opts(m.cap);
  // the weight set (sqp_reference.py: cost_set "W" on node 0, nodes 1..N-1, node N), column-major diagonal matrices
  double W0[36] = {}, W[36] = {}, WE[9] = {};
  for (int i = 0; i < 6; i++) {
    W0[i * 6 + i] = w->W0[i];
    W[i * 6 + i] = w->W[i];
  }
  for (int i = 0; i < 3; i++) WE[i * 3 + i] = w->WE[i];
  ocp_nlp_cost_model_set(m.config, m.dims, m.in, 0, "W", W0);
  for (int k = 1; k < NH; k++) ocp_nlp_cost_model_set(m.config, m.dims, m.in, k, "W", W);
  ocp_nlp_cost_model_set(m.config, m.dims, m.in, NH, "W", WE);
  name_ = std::string(a.name) + " " + weights;
}

SqpBackend::~SqpBackend() {
  if (p_ && p_->cap) {
    p_->api->free(p_->cap);
    p_->api->free_capsule(p_->cap);
  }
}

bool SqpBackend::solve(const std::string& request, double useq[NH * NU], SqpDiag& d) {
  Impl& m = *p_;
  d = SqpDiag{};
  // 0. parse (Python: [float(t) for t in text.split()]; strtod rounds as float() does)
  double v[N_FIELDS];
  {
    const char* s = request.c_str();
    int n = 0;
    for (;;) {
      while (*s == ' ' || *s == '\t' || *s == '\n' || *s == '\r') s++;
      if (!*s) break;
      if (n == N_FIELDS) throw std::runtime_error("SQP backend: request has too many numbers");
      char* e = nullptr;
      v[n++] = std::strtod(s, &e);
      if (e == s) throw std::runtime_error("SQP backend: request is not numeric");
      s = e;
    }
    if (n != N_FIELDS) throw std::runtime_error("SQP backend: request has " + std::to_string(n) + " numbers");
  }
  const double* x = v + 1;
  const double* xref = x + NX;
  const double* u_curr = xref + NH * NX;
  const double* warm = u_curr + NU;
  // 1. x0 = [x, u_curr]
  for (int i = 0; i < NX; i++) m.x0[i] = x[i];
  for (int j = 0; j < NU; j++) m.x0[NX + j] = u_curr[j];
  // 2. the guess: cold (x0 everywhere, u = warm) or the previous solution shifted by one stage
  d.cold = !m.warm;
  if (m.failed) {  // after a rejected solve: primal-dual iterates, slacks, integrator and HPIPM memory reset (weights,
    m.api->reset(m.cap);  // references and options kept), then the cold guess below
    m.failed = false;
  }
  if (!m.warm) {
    for (int k = 0; k <= NH; k++) m.set_x(k, m.x0);
    for (int k = 0; k < NH; k++) m.set_u(k, warm + k * NU);
  } else {
    double xs[(NH + 1) * SX], us[NH * NU];
    for (int k = 0; k <= NH; k++) m.get_x(k, xs + k * SX);
    for (int k = 0; k < NH; k++) m.get_u(k, us + k * NU);
    for (int k = 0; k < NH; k++) m.set_x(k, xs + (k + 1) * SX);
    for (int k = 0; k < NH - 1; k++) m.set_u(k, us + (k + 1) * NU);
  }
  // 3. node 0 fixed to x0; the references
  m.set_x(0, m.x0);
  ocp_nlp_constraints_model_set(m.config, m.dims, m.in, m.out, 0, "lbx", m.x0);
  ocp_nlp_constraints_model_set(m.config, m.dims, m.in, m.out, 0, "ubx", m.x0);
  double y[6] = {xref[0], xref[1], xref[2], 0.0, 0.0, 0.0};
  ocp_nlp_cost_model_set(m.config, m.dims, m.in, 0, "yref", y);
  for (int k = 1; k < NH; k++) {
    for (int j = 0; j < 3; j++) y[j] = xref[(k - 1) * NX + j];
    ocp_nlp_cost_model_set(m.config, m.dims, m.in, k, "yref", y);
  }
  double ye[3] = {xref[(NH - 1) * NX + 0], xref[(NH - 1) * NX + 1], xref[(NH - 1) * NX + 2]};
  ocp_nlp_cost_model_set(m.config, m.dims, m.in, NH, "yref", ye);
  // 4. solve
  int status;
  const double t0 = mono_us();
  if (!m.conv) {
    int phase = 1;
    ocp_nlp_solver_opts_set(m.config, m.opts, "rti_phase", &phase);
    m.api->solve(m.cap);
    const double t1 = mono_us();
    phase = 2;
    ocp_nlp_solver_opts_set(m.config, m.opts, "rti_phase", &phase);
    status = m.api->solve(m.cap);
    const double t2 = mono_us();
    d.t_prep_us = t1 - t0;
    d.t_fb_us = t2 - t1;
    d.t_total_us = t2 - t0;
  } else {
    status = m.api->solve(m.cap);
    d.t_total_us = mono_us() - t0;
  }
  d.nlp_status = status;
  ocp_nlp_get(m.solver, "sqp_iter", &d.sqp_iter);
  ocp_nlp_get(m.solver, "qp_status", &d.qp_status);
  ocp_nlp_get(m.solver, "qp_iter", &d.qp_iter);
  // 5. accepted?
  d.accepted = status == 0 || (m.conv && status == 2);
  m.warm = d.accepted;
  m.failed = !d.accepted;
  // 6. the plan
  for (int k = 0; k < NH; k++) m.get_u(k, useq + k * NU);
  double a[2];
  for (int j = 0; j < 2; j++)
    a[j] = nmpc27::KV_XY * (useq[j] * nmpc27::U_SCALE[j] + nmpc27::KP_XY * (m.x0[9 + j] - m.x0[j]) - m.x0[3 + j]) -
           nmpc27::KD_XY * m.x0[6 + j];
  d.a_ratio0 = std::hypot(a[0], a[1]) / nmpc27::A_SAT;
  return d.accepted;
}

void SqpBackend::diagnose(SqpDiag& d) {
  Impl& m = *p_;
  const double t0 = mono_us();
  ocp_nlp_eval_residuals(m.solver, m.in, m.out);
  ocp_nlp_get(m.solver, "res_stat", &d.res_stat);
  ocp_nlp_get(m.solver, "res_eq", &d.res_eq);
  ocp_nlp_eval_cost(m.solver, m.in, m.out);
  ocp_nlp_get(m.solver, "cost_value", &d.cost);
  // slack maxima: node 0 (ns0), nodes 1..N-1 (ns), node N (nse); the a_cmd,z box is two-sided (max of sl, su)
  double sl[8], su[8];
  auto upd = [&](double& acc, int idx, bool two_sided) {
    if (idx < 0) return;
    const double s = two_sided ? std::max(sl[idx], su[idx]) : su[idx];
    acc = std::isnan(acc) ? s : std::max(acc, s);
  };
  for (int k = 0; k <= NH; k++) {
    const int ns = k == 0 ? m.sl.ns0 : (k == NH ? m.sl.nse : m.sl.ns);
    if (ns == 0) continue;
    ocp_nlp_out_get(m.config, m.dims, m.out, k, "sl", sl);
    ocp_nlp_out_get(m.config, m.dims, m.out, k, "su", su);
    if (k == 0) {
      upd(d.slack_acc, m.sl.acc0, false);
      upd(d.slack_az, m.sl.az0, true);
    } else if (k == NH) {
      upd(d.slack_v, m.sl.ve, false);
    } else {
      upd(d.slack_acc, m.sl.acc, false);
      upd(d.slack_az, m.sl.az, true);
      upd(d.slack_v, m.sl.v, false);
    }
  }
  d.t_diag_us = mono_us() - t0;
}

}  // namespace x500

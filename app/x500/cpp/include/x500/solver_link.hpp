// The shell's solver link, as the solver thread uses it: the request goes out through send() (the tick, executor
// thread), the reply comes back through receive() (the solver thread). Implementations: TcpLink (the remote PL
// solve server, tcp_link.hpp) and, NMPC 2027, SqpLink (the SQP backend in this process, sqp_link.hpp).
#pragma once

#include <string>
#include <vector>

#include "x500/logbuf.hpp"
#include "x500/node_core.hpp"
#include "x500/plan.hpp"

namespace x500 {

struct SolverLink : Link {
  // the reply to the oldest request sent; rep.ok false: no plan (timed out / not accepted); m_reply: when it was ready
  virtual Reply receive(double& m_reply) = 0;
  virtual double t0() const = 0;         // when the last request was sent (mono)
  virtual void after_reply(long /*k*/) {}  // the solver thread, after the core took the reply to job k
  virtual std::vector<Log*> logs() { return {}; }  // extra logs for the writer
  std::string config_line;
  long timeouts = 0;
};

}  // namespace x500

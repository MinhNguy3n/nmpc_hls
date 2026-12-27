// NMPC 2027 (plan Task 4): the SQP backend on a recorded request sequence (x500_replay's OUT/requests.txt,
// "k<space>request text" per line), as the node's solver thread would see it. One line out per request:
//   k accepted nlp_status u0_x u0_y u0_z (m/s, %.17g) t_prep_us t_fb_us t_total_us sqp_iter qp_status res_stat a_ratio0
//   t_diag_us cost (cost added 2026-12-26 for the Task 7 board check, description only) qp_iter (appended 2026-12-27)
// test_sqp_backend.py compares the first six columns with app/x500/nmpc27/sqp_reference.py.
//   x500_sqp_replay REQUESTS OUT --variant A|B [--conv] --weights NAME [--pace-ms P] [--start-delay-s S] [--require-fifo]
// Exploratory R3 replay (deviations log 2026-12-27): --pace-ms starts request i at t0 + i*P (CLOCK_MONOTONIC, absolute
// sleep; the HIL tick at RTF 0.5 is 100 ms wall); --start-delay-s waits before the first request (after the solver is
// created) so the scheduling helper can set the policy; --require-fifo waits up to 15 s for SCHED_FIFO and exits 3 if
// it never comes. The policy, priority and CPU set at the first request are printed to stderr.
#include <sched.h>
#include <time.h>

#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>

#include "nmpc27_gen.hpp"
#include "x500/sqp_backend.hpp"

using namespace x500;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: x500_sqp_replay REQUESTS OUT --variant A|B [--conv] --weights NAME\n";
    return 2;
  }
  std::string variant = "B", weights = "W8m-rhalf";
  bool conv = false, require_fifo = false;
  double pace_ms = 0.0, start_delay_s = 0.0;
  for (int i = 3; i < argc; i++) {
    const std::string s = argv[i];
    if (s == "--variant" && i + 1 < argc) variant = argv[++i];
    else if (s == "--weights" && i + 1 < argc) weights = argv[++i];
    else if (s == "--conv") conv = true;
    else if (s == "--pace-ms" && i + 1 < argc) pace_ms = std::stod(argv[++i]);
    else if (s == "--start-delay-s" && i + 1 < argc) start_delay_s = std::stod(argv[++i]);
    else if (s == "--require-fifo") require_fifo = true;
    else {
      std::cerr << "unknown argument " << s << "\n";
      return 2;
    }
  }
  std::ifstream in(argv[1]);
  if (!in) {
    std::cerr << "cannot read " << argv[1] << "\n";
    return 2;
  }
  FILE* out = std::fopen(argv[2], "w");
  if (!out) {
    std::cerr << "cannot write " << argv[2] << "\n";
    return 2;
  }
  SqpBackend be(variant, conv, weights);
  auto sleep_s = [](double s) {
    if (s <= 0) return;
    timespec ts{static_cast<time_t>(s), static_cast<long>((s - static_cast<double>(static_cast<time_t>(s))) * 1e9)};
    nanosleep(&ts, nullptr);
  };
  sleep_s(start_delay_s);
  for (int w = 0; require_fifo && sched_getscheduler(0) != SCHED_FIFO; w++) {
    if (w >= 150) {
      std::cerr << "--require-fifo: not SCHED_FIFO after 15 s\n";
      return 3;
    }
    sleep_s(0.1);
  }
  {
    sched_param sp{};
    sched_getparam(0, &sp);
    cpu_set_t cs;
    CPU_ZERO(&cs);
    sched_getaffinity(0, sizeof cs, &cs);
    std::string cpus;
    for (int c = 0; c < CPU_SETSIZE; c++)
      if (CPU_ISSET(c, &cs)) cpus += (cpus.empty() ? "" : ",") + std::to_string(c);
    const int pol = sched_getscheduler(0);
    std::cerr << "sched at first request: policy " << (pol == SCHED_FIFO ? "SCHED_FIFO" : pol == SCHED_OTHER ? "SCHED_OTHER" : std::to_string(pol))
              << " priority " << sp.sched_priority << " cpus " << cpus << " pace_ms " << pace_ms << "\n";
  }
  timespec t0;
  clock_gettime(CLOCK_MONOTONIC, &t0);
  std::string line;
  double useq[NH * NU];
  long n = 0;
  while (std::getline(in, line)) {
    const auto sp = line.find(' ');
    if (sp == std::string::npos) continue;
    if (pace_ms > 0) {
      const double at = static_cast<double>(t0.tv_sec) + static_cast<double>(t0.tv_nsec) * 1e-9 + n * pace_ms * 1e-3;
      timespec ts{static_cast<time_t>(at), static_cast<long>((at - static_cast<double>(static_cast<time_t>(at))) * 1e9)};
      while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) != 0) {
      }
    }
    SqpDiag d;
    const bool ok = be.solve(line.substr(sp + 1), useq, d);
    be.diagnose(d);
    std::fprintf(out, "%s %d %d %.17g %.17g %.17g %.3f %.3f %.3f %d %d %.17g %.17g %.3f %.17g %d\n", line.substr(0, sp).c_str(),
                 ok ? 1 : 0, d.nlp_status, useq[0] * nmpc27::U_SCALE[0], useq[1] * nmpc27::U_SCALE[1],
                 useq[2] * nmpc27::U_SCALE[2], d.t_prep_us, d.t_fb_us, d.t_total_us, d.sqp_iter, d.qp_status,
                 d.res_stat, d.a_ratio0, d.t_diag_us, d.cost, d.qp_iter);
    n++;
  }
  std::fclose(out);
  std::cerr << be.name() << ": " << n << " requests\n";
  return 0;
}

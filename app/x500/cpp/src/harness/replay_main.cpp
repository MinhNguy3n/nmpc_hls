// x500_replay TAPE OUT: the lockstep identity harness (docs/x500/cpp_node_plan.md section 2.7). Runs the node core
// on a tape written by app/x500/sitl/cpp_tape.py (every delivery to the Python node, in order, with its time; the
// stub server's reply texts; the drawn charges) and writes what the comparison needs:
//   OUT/raw/<log>.npy, OUT/node_summary.json   the node's logs and summary (as the shell writes them)
//   OUT/requests.txt                           "k<space>request text" per request
//   OUT/x.npy                                  k, x sent (12) per request
//   OUT/pubs.npy                               every published message, in order (cpp_tape.PUB_COLUMNS)
// Both clocks of the core read the tape: now() = the event's ROS time (ns * 1e-9), mono() = the event's time (the
// Python reference serves time.monotonic from the replay clock).
#include <sys/stat.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "x500/node_core.hpp"

using namespace x500;

namespace {

struct Reader {
  std::vector<char> b;
  size_t i = 0;
  template <class T>
  T get() {
    if (i + sizeof(T) > b.size()) throw std::runtime_error("tape truncated");
    T v;
    std::memcpy(&v, b.data() + i, sizeof(T));
    i += sizeof(T);
    return v;
  }
  std::string str() {
    const uint32_t n = get<uint32_t>();
    if (i + n > b.size()) throw std::runtime_error("tape truncated");
    std::string s(b.data() + i, n);
    i += n;
    return s;
  }
  bool end() const { return i >= b.size(); }
};

struct TapeEnv : Env {
  double t = 0.0;
  int64_t now_ns = 0;
  double now() override { return static_cast<double>(now_ns) * 1e-9; }
  double mono() override { return t; }
  double thread_cpu() override { return 0.0; }
  double perf() override { return 0.0; }
  void info(const std::string&) override {}
  long rss_kb() override { return -1; }
};

struct Pubs : Out {
  TapeEnv* env;
  Log rows;
  Pubs() { rows.init("pubs", 20, 1 << 14); }
  void row(std::vector<double> r) {
    r.resize(20, NAN);
    rows.add(r.data(), 20);
  }
  void setpoint(const SetpointMsg& m) override {
    row({1, env->t, static_cast<double>(m.timestamp), m.position[0], m.position[1], m.position[2], m.velocity[0],
         m.velocity[1], m.velocity[2], m.acceleration[0], m.acceleration[1], m.acceleration[2], m.jerk[0], m.jerk[1],
         m.jerk[2], m.yaw, m.yawspeed});
  }
  void offboard_mode(const OcmMsg& m) override {
    row({2, env->t, static_cast<double>(m.timestamp), double(m.position), double(m.velocity), double(m.acceleration),
         double(m.attitude), double(m.body_rate), double(m.thrust_and_torque), double(m.direct_actuator)});
  }
  void command(const CommandMsg& m) override {
    row({3, env->t, static_cast<double>(m.timestamp), static_cast<double>(m.command), m.param1, m.param2,
         double(m.target_system), double(m.target_component), double(m.source_system), double(m.source_component),
         double(m.from_external)});
  }
};

struct TapeLink : Link {
  std::string last;
  void send(const std::string& text) override { last = text; }
};

struct TapeCharge : ChargeSource {
  std::vector<std::pair<double, double>> v;
  size_t i = 0;
  std::pair<double, double> draw() override {
    if (i >= v.size()) throw std::runtime_error("the tape has no more charges");
    return v[i++];
  }
};

std::vector<std::string> split_args(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == '\x1f') {
      out.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  if (!cur.empty()) out.push_back(cur);
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: x500_replay TAPE OUT [--points-dir DIR]\n";
    return 2;
  }
  std::string points_dir = X500_POINTS_DIR, extra_args;
  bool reuse_replies = false;  // (go-step4-readiness 3.2) a tick beyond the recorded replies gets the last one
  long solver_dead_at = -1;    // (go-session0-fixes 2.2) from tick K on the solver thread is dead: no reply completes
  for (int i = 3; i < argc; i++) {
    const std::string s = argv[i];
    if (s == "--points-dir" && i + 1 < argc) points_dir = argv[++i];
    else if (s == "--extra-args" && i + 1 < argc) extra_args = argv[++i];
    else if (s == "--reuse-replies") reuse_replies = true;
    else if (s == "--solver-dead-at" && i + 1 < argc) solver_dead_at = std::atol(argv[++i]);
  }
  const std::string out = argv[2];
  mkdir(out.c_str(), 0755);
  mkdir((out + "/raw").c_str(), 0755);
  Reader r;
  {
    std::ifstream f(argv[1], std::ios::binary);
    if (!f) {
      std::cerr << "cannot read " << argv[1] << "\n";
      return 2;
    }
    r.b.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
  }
  char magic[8];
  for (char& c : magic) c = r.get<char>();
  if (std::string(magic, 8) != "X5TAPE1\n") {
    std::cerr << "not a tape\n";
    return 2;
  }
  // header records: args (30), server config line (31), charges (33), wall0 (34), replies (32); then events
  std::vector<std::string> args;
  std::string cfg_line;
  std::map<long, std::string> replies;
  TapeCharge charges;
  double wall0 = 0.0;
  std::vector<size_t> ev_pos;
  while (!r.end()) {
    const uint8_t kind = r.get<uint8_t>();
    if (kind == 30) {
      args = split_args(r.str());
    } else if (kind == 31) {
      cfg_line = r.str();
    } else if (kind == 32) {
      const long k = static_cast<long>(r.get<int64_t>());
      replies[k] = r.str();
    } else if (kind == 33) {
      const uint32_t n = r.get<uint32_t>();
      for (uint32_t j = 0; j < n; j++) {
        const double a = r.get<double>(), b = r.get<double>();
        charges.v.push_back({a, b});
      }
    } else if (kind == 34) {
      wall0 = r.get<double>();
    } else if (kind == 99) {
      break;  // events follow
    } else {
      std::cerr << "unknown header record " << int(kind) << "\n";
      return 2;
    }
  }
  {
    std::istringstream es(extra_args);
    std::string w;
    while (es >> w) args.push_back(w);
  }
  Config cfg = parse_args(args, /*allow_drawn=*/true);
  cfg.point = load_point(points_dir + "/" + cfg.px4cl_point + ".json");
  TapeEnv env;
  Pubs pubs;
  pubs.env = &env;
  TapeLink link;
  FixedCharge fixed(cfg.charge_fixed.value_or(0.0));
  // a fixed charge: the node's own (the tape's draws are that constant); a drawn one (node_replay's defaults): the tape's
  ChargeSource& ch = (cfg.charge_fixed || charges.v.empty()) ? static_cast<ChargeSource&>(fixed) : charges;
  std::vector<Job> posted;
  bool solver_died = false;
  NodeCore node(cfg, env, pubs, link, ch, [&](Job j) { posted.push_back(std::move(j)); });
  // the HIL link's config line and the node's init event (arena_node: "HIL: solver ...")
  {
    std::istringstream is(cfg_line);
    std::string w;
    std::vector<std::string> tok;
    while (is >> w) tok.push_back(w);
    if (tok.empty() || tok[0] != "config") throw std::runtime_error("no config line on the tape");
    std::string conf = "[";
    for (int i = 1; i <= 4; i++) conf += (i > 1 ? ", " : "") + tok.at(i);
    conf += "]";
    for (size_t i = 5; i < tok.size(); i++) {
      if (tok[i].rfind("backend=", 0) == 0) node.hil_backend = tok[i].substr(8);
      if (tok[i].rfind("model=", 0) == 0) node.hil_model = tok[i].substr(6);
    }
    node.hil_config = conf;
    env.t = wall0;
    env.now_ns = static_cast<int64_t>(std::nearbyint(wall0 * 1e9));
    node.event("HIL: solver " + cfg.remote + ", backend " + node.hil_backend + ", model " + node.hil_model +
               ", config " + conf);
    if (!cfg.remote_model.empty() && node.hil_model != cfg.remote_model)
      throw std::runtime_error("HIL: the server reports another model");
  }
  node.set_wall0(wall0);
  Log reqx;
  reqx.init("x", 13, 4096);
  std::ofstream reqs(out + "/requests.txt");
  long n_ev = 0;
  while (!r.end() && !node.done()) {
    const uint8_t kind = r.get<uint8_t>();
    env.t = r.get<double>();
    env.now_ns = r.get<int64_t>();
    n_ev++;
    switch (kind) {
      case 1: {
        OdomIn m;
        m.timestamp = r.get<uint64_t>();
        m.timestamp_sample = r.get<uint64_t>();
        m.pose_frame = r.get<int32_t>();
        m.velocity_frame = r.get<int32_t>();
        for (double& v : m.position) v = r.get<double>();
        for (double& v : m.q) v = r.get<double>();
        for (double& v : m.velocity) v = r.get<double>();
        for (double& v : m.angular_velocity) v = r.get<double>();
        node.callback_mark();
        node.on_odom(m);
        break;
      }
      case 2: {
        LposIn m;
        m.timestamp = r.get<uint64_t>();
        m.timestamp_sample = r.get<uint64_t>();
        m.ax = r.get<double>();
        m.ay = r.get<double>();
        m.az = r.get<double>();
        node.callback_mark();
        node.on_lpos(m);
        break;
      }
      case 3: {
        const int64_t sec = r.get<int64_t>(), ns = r.get<int64_t>();
        node.callback_mark();
        node.on_mocap(sec, ns);
        break;
      }
      case 4:
        node.callback_mark();
        node.stream();
        break;
      case 5: {
        node.callback_mark();
        node.tick();
        for (const Job& j : posted) {
          if (solver_dead_at >= 0 && j.k >= solver_dead_at) {  // the shell's solver thread ended: never completed
            if (!solver_died) {
              solver_died = true;
              node.solver_died("server: error (harness: --solver-dead-at " + std::to_string(solver_dead_at) + ")");
            }
            continue;
          }
          auto it = replies.find(j.k);
          if (it == replies.end() && reuse_replies && !replies.empty()) it = std::prev(replies.end());
          if (it == replies.end()) throw std::runtime_error("no reply for k " + std::to_string(j.k));
          Reply rep;
          if (it->second == "TIMEOUT") {  // the stub withheld it: the read timed out (cpp_tape --timeout-ks)
            rep.ok = false;
          } else {
            std::istringstream is(it->second);
            std::string ln;
            bool ended = false;
            while (std::getline(is, ln))
              if (parse_reply_line(ln, rep)) {
                ended = true;
                break;
              }
            if (!ended || !rep.has_u || !rep.has_J)
              throw std::runtime_error("incomplete reply for k " + std::to_string(j.k));
            rep.ok = true;
          }
          reqs << j.k << ' ' << link.last;
          double row[13];
          row[0] = static_cast<double>(j.k);
          for (int i = 0; i < 12; i++) row[1 + i] = j.x_pred[i];
          reqx.add(row, 13);
          node.complete(j, rep, env.t, env.now(), env.t, 0.0);
        }
        posted.clear();
        break;
      }
      case 6: {
        StatusIn s;
        s.nav_state = static_cast<long>(r.get<int64_t>());
        s.arming_state = static_cast<long>(r.get<int64_t>());
        s.failsafe = r.get<uint8_t>() != 0;
        s.pre_flight_checks_pass = r.get<uint8_t>() != 0;
        s.system_id = r.get<uint8_t>();
        s.component_id = r.get<uint8_t>();
        node.callback_mark();
        node.on_status(s);
        break;
      }
      case 7: {
        const bool l = r.get<uint8_t>() != 0;
        node.callback_mark();
        node.on_land(l);
        break;
      }
      case 8: {
        const bool lost = r.get<uint8_t>() != 0, lpi = r.get<uint8_t>() != 0;
        node.callback_mark();
        node.on_fs(lost, lpi);
        break;
      }
      case 20: {
        const uint32_t n = r.get<uint32_t>(), c = r.get<uint32_t>();
        std::vector<std::vector<double>> rows(n, std::vector<double>(c));
        for (auto& row : rows)
          for (double& v : row) v = r.get<double>();
        node.replay_go_active(rows, env.t);
        break;
      }
      default:
        std::cerr << "unknown event " << int(kind) << "\n";
        return 2;
    }
  }
  if (!node.done()) node.finish("complete", "replay end");
  for (Log* l : node.logs()) write_npy(out + "/raw/" + l->name + ".npy", *l);
  write_npy(out + "/x.npy", reqx);
  write_npy(out + "/pubs.npy", pubs.rows);
  std::ofstream(out + "/node_summary.json") << node.summary_json(",\n \"harness\": {\"events\": " +
                                                                  std::to_string(n_ev) + "}");
  std::cout << "x500_replay: " << n_ev << " events, " << node.ticks() << " ticks, " << pubs.rows.rows()
            << " messages\n";
  return 0;
}

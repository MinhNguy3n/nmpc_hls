#include "x500/node_core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "x500/pyarith.hpp"

namespace x500 {

const char* const PHASES[8] = {"preflight", "takeoff", "hover_start", "active", "hold_end", "land", "done", "dry"};
static const double NAN3[3] = {NAN, NAN, NAN};

// ------------------------------------------------------------------------------------------------ configuration
static double to_f(const std::string& s) {
  char* e = nullptr;
  const double v = std::strtod(s.c_str(), &e);
  if (e == s.c_str() || *e) throw std::invalid_argument("not a number: " + s);
  return v;
}
static long to_i(const std::string& s) {
  char* e = nullptr;
  const long v = std::strtol(s.c_str(), &e, 10);
  if (e == s.c_str() || *e) throw std::invalid_argument("not an integer: " + s);
  return v;
}

Config parse_args(const std::vector<std::string>& in, bool allow_drawn) {
  std::vector<std::string> a;
  for (const auto& s : in) {  // --flag=value -> --flag value
    const auto eq = s.find('=');
    if (s.rfind("--", 0) == 0 && eq != std::string::npos) {
      a.push_back(s.substr(0, eq));
      a.push_back(s.substr(eq + 1));
    } else {
      a.push_back(s);
    }
  }
  Config c;
  std::string mode;
  bool variant_given = false;
  for (size_t i = 0; i < a.size(); i++) {
    const std::string& f = a[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= a.size()) throw std::invalid_argument(f + " needs a value");
      return a[++i];
    };
    if (f == "--mode") mode = val();
    else if (f == "--variant") {
      c.sqp_variant = val();
      variant_given = true;
    } else if (f == "--conv") c.sqp_conv = true;
    else if (f == "--sqp-weights") c.sqp_weights = val();
    else if (f == "--weights") c.weights = to_i(val());
    else if (f == "--px4cl-point") c.px4cl_point = val();
    else if (f == "--ref") c.ref = val();
    else if (f == "--yaw-mode") c.yaw_mode = val();
    else if (f == "--seed") c.seed = to_i(val());
    else if (f == "--charge-mode") c.charge_mode = val();
    else if (f == "--gt-topic") c.gt_topic = val();
    else if (f == "--wall-limit") c.wall_limit = to_f(val());
    else if (f == "--out") c.out = val();
    else if (f == "--state-est") c.state_est = val();
    else if (f == "--ref-start") c.ref_start = true;
    else if (f == "--remote") c.remote = val();
    else if (f == "--lean-callbacks") c.lean_callbacks = true;
    else if (f == "--system-time") c.system_time = true;
    else if (f == "--remote-model") c.remote_model = val();
    else if (f == "--remote-deadline") c.remote_deadline = to_f(val());
    else if (f == "--hil-max-consecutive") c.hil_max_consecutive = to_i(val());
    else if (f == "--hil-max-miss-frac") c.hil_max_miss_frac = to_f(val());
    else if (f == "--stale-odom") c.stale_odom = to_f(val());
    else if (f == "--stale-acc") c.stale_acc = to_f(val());
    else if (f == "--stale-ticks") c.stale_ticks = to_i(val());
    else if (f == "--gt-off") c.gt_off = true;
    else if (f == "--charge-fixed") c.charge_fixed = to_f(val());
    else if (f == "--no-tick-logs") c.tick_logs = false;
    else if (f == "--test-throw-at-tick") c.test_throw_at_tick = to_i(val());  // TEST ONLY: the crash path
    else if (f == "--dry") c.dry = true;                                      // go-step4-readiness 3.2
    else if (f == "--dry-duration") c.dry_duration = to_f(val());
    else if (f == "--gc-pause-active") {
      c.gc_pause_active = true;
      c.ignored.push_back(f);
    } else if (f == "--switch-interval" || f == "--solver" || f == "--duration") {
      c.ignored.push_back(f + " " + val());
    } else if (f == "--lead" || f == "--stream-lead" || f == "--stress-node") {
      if (to_f(val()) != 0.0) throw std::invalid_argument(f + " is not ported (0 only)");
    } else if (f == "--stall-at") {
      if (to_i(val()) != 0) throw std::invalid_argument("--stall-at is not ported");
    } else if (f == "--stall-s") {
      val();
    } else {
      throw std::invalid_argument("not ported or unknown: " + f);
    }
  }
  if (mode != "px4cl" && mode != "sqp") throw std::invalid_argument("--mode px4cl|sqp only (got '" + mode + "')");
  c.mode = mode;
  if (mode == "px4cl") {
    if (c.remote.empty()) throw std::invalid_argument("--remote HOST:PORT is required (the solver is the link)");
    if (variant_given || c.sqp_conv || !c.sqp_weights.empty())
      throw std::invalid_argument("--variant, --conv and --sqp-weights need --mode sqp");
  } else {
    if (!c.remote.empty()) throw std::invalid_argument("--mode sqp solves in this process: no --remote");
    if (c.sqp_variant != "A" && c.sqp_variant != "B") throw std::invalid_argument("--variant A|B");
    if (c.sqp_conv && c.sqp_variant != "B") throw std::invalid_argument("--conv: variant B only");
    if (c.sqp_weights.empty()) throw std::invalid_argument("--mode sqp needs --sqp-weights NAME");
  }
  if (c.yaw_mode != "tangent" && c.yaw_mode != "constant") throw std::invalid_argument("--yaw-mode tangent|constant");
  if (c.state_est != "node" && c.state_est != "n2b") throw std::invalid_argument("--state-est node|n2b");
  ref::id_of(c.ref);
  if (!c.charge_fixed && !allow_drawn) throw std::invalid_argument("--charge-fixed is required (no drawn charge)");
  if (c.charge_fixed && c.charge_mode != "board_distribution" && c.charge_mode != "fixed_max")
    throw std::invalid_argument("--charge-mode");
  return c;
}

Point load_point(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  const std::string s = ss.str();
  auto num = [&](const std::string& key) {
    const std::string pat = "\"" + key + "\":";
    const auto p = s.find(pat);
    if (p == std::string::npos) throw std::runtime_error(path + ": no " + key);
    return std::strtod(s.c_str() + p + pat.size(), nullptr);
  };
  Point pt;
  const auto pn = s.find("\"name\":");
  if (pn != std::string::npos) {
    const auto q0 = s.find('"', pn + 7), q1 = s.find('"', s.find('"', pn + 7) + 1);
    pt.name = s.substr(q0 + 1, q1 - q0 - 1);
  }
  pt.Kp_xy = num("Kp_xy");
  pt.Kv_xy = num("Kv_xy");
  pt.Kd_xy = num("Kd_xy");
  pt.Kp_z = num("Kp_z");
  pt.Kv_z = num("Kv_z");
  pt.Kd_z = num("Kd_z");
  pt.tau_xy = num("tau_xy");
  pt.v_xy_box = num("v_xy_box");
  pt.v_z_box = num("v_z_box");
  pt.a_xy_max = num("a_xy_max");
  pt.a_z_up = num("a_z_up");
  pt.a_z_dn = num("a_z_dn");
  pt.v_valid_xy = num("v_valid_xy");
  pt.v_valid_z = num("v_valid_z");
  return pt;
}

// ------------------------------------------------------------------------------------------------ construction

NodeCore::NodeCore(const Config& cfg, Env& env, Out& out, Link& link, ChargeSource& charge,
                   std::function<void(Job)> post)
    : c_(cfg), env_(env), out_(out), link_(link), charge_(charge), post_(std::move(post)), consts_(cfg.point),
      u_scale_(cfg.point.u_scale()), ref_id_(ref::id_of(cfg.ref)), n2b_(cfg.state_est == "n2b"),
      yaw_const_(cfg.yaw_mode == "constant") {
  // bounded (the node, a writer thread takes the chunks): rows for CHUNK_S = 120 s at the highest expected rate
  // (go-session0-logging 3.1: a writer stalled up to 120 s drops nothing; it was 10 s), never reallocated, pre-faulted;
  // unbounded (the harness): every row in memory, a first reserve for 200 s of a run
  const bool b = cfg.chunked_logs;
  auto rows = [b](double hz) {
    return b ? static_cast<size_t>(hz * CHUNK_S) + 16 : static_cast<size_t>(hz * 200.0) + 64;
  };
  if (b) events_.reserve(EVENTS_CAP);
  L_odom_raw.init("odom_raw", 19, rows(250), b);
  L_stream.init("stream", 11, rows(100), b);
  L_ticks.init("ticks", 44, rows(40), b);
  L_status.init("status", 4, rows(20), b);
  L_fs.init("fs", 3, rows(20), b);
  L_solves.init("solves", 546, rows(40), b);
  L_tickx.init("tickx", 14, rows(40), b);
  L_lpos.init("lpos", 3, rows(250), b);
  L_timesync.init("timesync", 6, rows(50), b);
  L_mocap.init("mocap", 3, rows(250), b);
  L_stages.init("stages", 14, rows(40), b);
  L_hil.init("hil", 8, rows(40), b);
  L_gt.init("gt", 8, rows(500), b);
  L_uplink.init("uplink", 2, rows(1), b);
  L_rx.init("rx", 4, rows(60), b);
  L_dry.init("dry", 7, rows(40), b);
  // start_pose: ref_at(ref, 0).p, .yaw
  const V3 p0 = ref::ref_p(ref_id_, 0.0);
  for (int i = 0; i < 3; i++) p_start_[i] = p0[i];
  yaw_start_ = yaw_at(0.0);
  for (int i = 0; i < 3; i++) {
    last_sp_p_[i] = p_start_[i];
    last_sp_v_[i] = 0.0;
  }
  stale_.odom_s = c_.stale_odom;
  stale_.acc_s = c_.stale_acc;
  stale_.ticks = c_.stale_ticks;
  if (c_.ref_start) {  // ref_start_u: np.clip(ref_at(ref, 0).v / U_SCALE, -100, 100)
    const V3 v = ref::ref_v(ref_id_, 0.0);
    for (int i = 0; i < 3; i++) {
      double x = v[i] / u_scale_[i];
      if (!std::isnan(x)) {
        x = (x > -100.0) ? x : -100.0;
        x = (x < 100.0) ? x : 100.0;
      }
      seq_.u_curr[i] = x;
    }
  }
}

std::vector<Log*> NodeCore::logs() {
  return {&L_odom_raw, &L_stream, &L_ticks, &L_status, &L_fs,     &L_solves, &L_tickx, &L_lpos,
          &L_timesync, &L_mocap,  &L_stages, &L_hil,   &L_gt, &L_uplink, &L_rx,     &L_dry};
}

// A tick-timer firing without a tick: counted by where it fell (header: tick_skip_*_). Changes no state.
void NodeCore::count_tick_skip() {
  const int i = phase_index();
  if (i == 3 || i == 7)  // "active" (flight: supervisor failed or no valid state) or "dry" (dry: never, active_t0_ is
    tick_skip_in_phase_ += 1;  // set with the phase)
  else if (i >= 0 && i < 3)
    tick_skip_before_ += 1;
  else
    tick_skip_after_ += 1;
}

int NodeCore::phase_index() const {
  for (int i = 0; i < 8; i++)
    if (phase_ == PHASES[i]) return i;
  return -1;
}

// ------------------------------------------------------------------------------------------------ callbacks
void NodeCore::gap_mark(int kind) {
  const double t = env_.mono();
  if (!gap_last_[kind] && kind == 0) first_cb_wall_ = t;
  if (gap_last_[kind]) {
    const double g = t - *gap_last_[kind];
    auto it = gap_[kind].find(phase_);
    if (it == gap_[kind].end() || g > it->second[0] * 1e-3) gap_[kind][phase_] = {1e3 * g, t, env_.now()};
  }
  gap_last_[kind] = t;
}

void NodeCore::callback_mark() { gap_mark(0); }

void NodeCore::on_odom(const OdomIn& m) {
  const double t_avail = env_.now();
  State s = odometry_lean(m, unwrap_);
  if (!s.valid && !body_frame_reported_ && s.reason == REFUSED_BODY_FRAME) {
    body_frame_reported_ = true;
    event(std::string("odometry: ") + REFUSED_BODY_FRAME);
  }
  state_ = s;
  t_odom_recv_ = t_avail;
  if (s.valid) {  // cl: always
    const double ts = static_cast<double>(m.timestamp_sample) * 1e-6;
    vhist_.push_back({ts, {s.vel[0], s.vel[1], s.vel[2]}});
    if (vhist_.size() > 40) vhist_.pop_front();
    if (n2b_) {
      phist_.push_back({ts, {s.pos[0], s.pos[1], s.pos[2]}, {s.vel[0], s.vel[1], s.vel[2]}});
      if (phist_.size() > 100) phist_.pop_front();
    }
  }
  L_odom_raw.add({t_avail, env_.mono(), static_cast<double>(m.timestamp), static_cast<double>(m.timestamp_sample),
                  static_cast<double>(m.pose_frame), static_cast<double>(m.velocity_frame), m.position[0],
                  m.position[1], m.position[2], m.q[0], m.q[1], m.q[2], m.q[3], m.velocity[0], m.velocity[1],
                  m.velocity[2], m.angular_velocity[0], m.angular_velocity[1], m.angular_velocity[2]});
}

void NodeCore::on_lpos(const LposIn& m) {
  const double t_avail = env_.now();
  L_lpos.add({t_avail, static_cast<double>(m.timestamp) * 1e-6, static_cast<double>(m.timestamp_sample) * 1e-6});
  const double ned[3] = {m.ax, m.ay, m.az};
  const V3 enu = t_times(ned);
  acc_buf_.push_back({static_cast<double>(m.timestamp_sample) * 1e-6, {enu[0], enu[1], enu[2]}});
  if (acc_buf_.size() > 100) acc_buf_.pop_front();
}

void NodeCore::on_timesync(const TimesyncIn& m) {
  L_rx.add({env_.now(), env_.mono(), 4.0, m.timestamp * 1e-6});
  L_timesync.add({env_.now(), m.timestamp * 1e-6, m.remote_timestamp * 1e-6, m.observed_offset * 1e-6,
                  m.estimated_offset * 1e-6, m.round_trip_time * 1e-6});
}

void NodeCore::on_status(const StatusIn& m) {
  L_rx.add({env_.now(), env_.mono(), 1.0, static_cast<double>(m.timestamp) * 1e-6});
  if (!status_ || m.nav_state != status_->nav_state || m.arming_state != status_->arming_state)
    L_status.add({env_.now(), static_cast<double>(m.nav_state), static_cast<double>(m.arming_state),
                  m.failsafe ? 1.0 : 0.0});
  // go-step4-lab 2.3: dry mode builds no command, so the target event of cmd() never fires; the vehicle's ID is logged
  // here instead (on the first status and on every change), for the smoke run's check (expected 2 on the 6C)
  if (c_.dry && (m.system_id != dry_status_sys_ || m.component_id != dry_status_comp_)) {
    dry_status_sys_ = m.system_id;
    dry_status_comp_ = m.component_id;
    event("vehicle_status: system " + std::to_string(dry_status_sys_) + " component " +
          std::to_string(dry_status_comp_) + " (dry mode: the command target if commands existed; none is sent)");
  }
  status_ = m;
}

void NodeCore::on_land(bool landed, uint64_t ts) {
  L_rx.add({env_.now(), env_.mono(), 2.0, static_cast<double>(ts) * 1e-6});
  landed_ = landed;
}

void NodeCore::on_fs(bool lost, bool lpi, uint64_t ts) {
  L_rx.add({env_.now(), env_.mono(), 3.0, static_cast<double>(ts) * 1e-6});
  if (!fs_offboard_lost_ || lost != *fs_offboard_lost_)
    L_fs.add({env_.now(), lost ? 1.0 : 0.0, lpi ? 1.0 : 0.0});
  fs_offboard_lost_ = lost;
}

void NodeCore::on_mocap(int64_t sec, int64_t nanosec) {
  const double c = static_cast<double>(sec) + static_cast<double>(nanosec) * 1e-9;
  mocap_capture_ = !mocap_capture_ ? c : py_max(*mocap_capture_, c);
  L_mocap.add({env_.now(), env_.mono(), c});
}

void NodeCore::on_gt(const GtIn& m) {
  const double st = m.stamp;
  L_gt.add({st, m.p[0], m.p[1], m.p[2], m.q[0], m.q[1], m.q[2], m.q[3]});
  const auto faces = sv::net_contact(m.p);
  if (!faces.empty()) {
    std::string f;
    for (size_t i = 0; i < faces.size(); i++) f += (i ? "," : "") + faces[i];
    if (contacts_.empty() || st - contacts_.back().first > 0.5) event("NET CONTACT (truth): " + f);
    contacts_.push_back({st, f});
  }
}

// ------------------------------------------------------------------------------------------------ helpers
void NodeCore::event(const std::string& name) {
  {
    std::lock_guard<std::mutex> g(ev_m_);
    if (c_.chunked_logs && events_.size() >= EVENTS_CAP) {  // bounded in the node: dropped and counted, never grown
      events_dropped_++;
      return;
    }
    events_.push_back({name, env_.now(), env_.mono(), phase_});
  }
  env_.info(name);
}

void NodeCore::solver_died(const std::string& why) {
  event("solver thread: " + why);
  if (c_.dry && !done()) finish("failed", "solver thread: " + why);
}

void NodeCore::stream_push(const double* r) {
  StreamRow x;
  x.t = r[0];
  for (int j = 0; j < 3; j++) {
    x.p[j] = r[4 + j];
    x.v[j] = r[7 + j];
  }
  stream_ring_.push_back(x);
  if (stream_ring_.size() > 40) stream_ring_.pop_front();
  stream_count_++;
}

void NodeCore::drain_events(std::string& out) {
  std::lock_guard<std::mutex> g(ev_m_);
  for (; ev_flushed_ < events_.size(); ev_flushed_++) {
    const auto& e = events_[ev_flushed_];
    out += "{\"event\": " + Json::esc(e.name) + ", \"t_sim\": " + Json::num(e.t_sim) + ", \"wall\": " +
           Json::num(e.wall) + ", \"phase\": " + Json::esc(e.phase) + "}\n";
  }
}

void NodeCore::set_phase(const std::string& ph) {
  if (ph == "active" || phase_ == "active")
    rss_points_[ph == "active" ? "enter_active" : "leave_active"] = {env_.rss_kb(), env_.now()};
  phase_ = ph;
  phase_t0_ = env_.now();
  event("phase " + ph);
}

void NodeCore::cmd(int c, double p1, double p2) {
  if (c_.dry) throw std::logic_error("dry mode: no vehicle_command may be sent");  // (never reached: no caller in dry)
  // go-step4-readiness 3.1: addressed to the vehicle's own system and component (vehicle_status); none before a status
  if (!status_) return;
  if (status_->system_id != cmd_target_sys_ || status_->component_id != cmd_target_comp_) {
    cmd_target_sys_ = status_->system_id;
    cmd_target_comp_ = status_->component_id;
    event("vehicle_command target system " + std::to_string(cmd_target_sys_) + " component " +
          std::to_string(cmd_target_comp_) + " (from vehicle_status)");
  }
  CommandMsg m;
  m.target_system = static_cast<uint8_t>(status_->system_id);
  m.target_component = static_cast<uint8_t>(status_->component_id);
  m.timestamp = state_ ? state_->t_us : 0;
  m.command = static_cast<uint32_t>(c);
  m.param1 = static_cast<float>(p1);
  m.param2 = static_cast<float>(p2);
  out_.command(m);
}

void NodeCore::send(const double p_enu[3], const double* v_enu, double yaw_enu, int source) {
  gap_mark(1);
  static const double Z3[3] = {0.0, 0.0, 0.0};
  double p[3], v[3], y;
  setpoint_to_ned_lean(p_enu, v_enu ? v_enu : Z3, yaw_enu, p, v, y);
  const uint64_t ts = state_ ? state_->t_us : 0;
  OcmMsg o;
  o.timestamp = ts;
  o.position = true;
  SetpointMsg s;
  s.timestamp = ts;
  for (int i = 0; i < 3; i++) {
    s.position[i] = static_cast<float>(p[i]);
    s.velocity[i] = v_enu ? static_cast<float>(v[i]) : NAN;
    s.acceleration[i] = NAN;
    s.jerk[i] = NAN;
  }
  s.yaw = static_cast<float>(y);
  s.yawspeed = NAN;
  if (c_.dry) {  // go-step4-readiness 3.4: PX4 stamps a 0 timestamp with its receive time; yawspeed carries a sequence
    o.timestamp = 0;  // number (PX4 ignores both outside Offboard, which dry mode never requests): each ULog sample of
    s.timestamp = 0;  // trajectory_setpoint is matched to its send exactly
    s.yawspeed = static_cast<float>(++dry_seq_);
    // PX4's own flight-mode manager also publishes trajectory_setpoint outside Offboard, so the ULog rarely holds the
    // node's; offboard_control_mode has no other publisher. Its low four bits carry the sequence modulo 16 in the
    // flags after `position`, which stays true: PX4 reads them only if position is false (control_mode.cpp, an
    // if-else chain; offboardCheck.cpp: availability is any flag), so the flags change nothing in PX4.
    o.velocity = (dry_seq_ & 1u) != 0;
    o.acceleration = (dry_seq_ & 2u) != 0;
    o.attitude = (dry_seq_ & 4u) != 0;
    o.body_rate = (dry_seq_ & 8u) != 0;
  }
  out_.offboard_mode(o);
  out_.setpoint(s);
  for (int i = 0; i < 3; i++) {
    last_sp_p_[i] = p_enu[i];
    last_sp_v_[i] = v_enu ? v_enu[i] : 0.0;
  }
  const double* vv = v_enu ? v_enu : NAN3;
  const double row[11] = {env_.now(), env_.mono(), static_cast<double>(phase_index()), static_cast<double>(source),
                          p_enu[0], p_enu[1], p_enu[2], vv[0], vv[1], vv[2], yaw_enu};
  L_stream.add(row, 11);
  stream_push(row);
}

void NodeCore::finish(const std::string& outcome, const std::string& reason) {
  if (!result_) {
    result_ = std::make_pair(outcome, reason);
    event("done: " + outcome + " " + reason);
  }
  phase_ = "done";
}

void NodeCore::replay_go_active(const std::vector<std::vector<double>>& stream0, double t_active) {
  for (const auto& r : stream0) {
    L_stream.add(r.data(), static_cast<int>(r.size()));
    stream_push(r.data());
  }
  const auto& last = stream0.back();
  for (int i = 0; i < 3; i++) {
    last_sp_p_[i] = last[4 + i];
    last_sp_v_[i] = nan_to_num(last[7 + i]);
  }
  callback_mark();  // the status delivery goes through the callback wrapper
  StatusIn st;
  st.nav_state = NAV_STATE_OFFBOARD;
  st.arming_state = ARMING_STATE_ARMED;
  st.failsafe = false;
  st.pre_flight_checks_pass = true;
  st.system_id = 1;
  st.component_id = 1;
  on_status(st);
  landed_ = false;
  set_phase("active");
  active_t0_ = t_active;
}

// ------------------------------------------------------------------------------------------------ the tick
bool NodeCore::n2b_x_pred(double t_meas, double t_apply, const double psp[3], X12& out) {
  // logs["stream"][-40:]: the last 40 stream rows, kept in their own ring (the log itself is written out in chunks)
  if (phist_.size() < 2 || acc_buf_.size() < 2 || stream_count_ < 2) return false;
  std::vector<double> ts_, ps_, vs_;
  ts_.reserve(80);
  ps_.reserve(240);
  vs_.reserve(240);
  for (const auto& r : stream_ring_) {
    ts_.push_back(r.t + 0.0);  // + stream_lead
    for (int j = 0; j < 3; j++) ps_.push_back(r.p[j]);
    for (int j = 0; j < 3; j++) vs_.push_back(nan_to_num(r.v[j]));
  }
  std::map<long, std::pair<std::shared_ptr<const Plan>, double>> plans;
  std::map<long, double> expected;
  {
    std::lock_guard<std::mutex> g(lock_);
    plans = plans_;
    expected = expected_;
  }
  double tf = ts_.back() + 1.0 / STREAM_HZ;
  while (tf <= t_apply + 1e-9) {
    long best = 0;
    bool ok = false;
    for (const auto& kv : plans) {
      auto e = expected.find(kv.first);
      const double ex = e == expected.end() ? 1e9 : e->second;
      if (ex <= tf && kv.second.second <= ex + 1e-9) {
        if (!ok || kv.first > best) best = kv.first;
        ok = true;
      }
    }
    double p[3], v[3];
    if (ok) {
      plans[best].first->setpoint(tf, p, v);
    } else {
      for (int j = 0; j < 3; j++) {
        p[j] = ps_[ps_.size() - 3 + j];
        v[j] = vs_[vs_.size() - 3 + j];
      }
    }
    ts_.push_back(tf);
    for (int j = 0; j < 3; j++) ps_.push_back(p[j]);
    for (int j = 0; j < 3; j++) vs_.push_back(v[j]);
    tf += 1.0 / STREAM_HZ;
  }
  std::vector<double> ot, op, ov, at, aa;
  for (const auto& h : phist_) {
    ot.push_back(h.t);
    op.insert(op.end(), h.p, h.p + 3);
    ov.insert(ov.end(), h.v, h.v + 3);
  }
  for (const auto& h : acc_buf_) {
    at.push_back(h.t);
    aa.insert(aa.end(), h.a, h.a + 3);
  }
  const X12 xs = n2b_state(t_meas, t_apply, ot, op, ov, at, aa, ts_, ps_, vs_, consts_);
  for (int i = 0; i < 9; i++) out[i] = xs[i];
  for (int i = 0; i < 3; i++) out[9 + i] = psp[i];
  return true;
}

void NodeCore::tick() {
  if (c_.dry) {
    tick_dry();
    return;
  }
  const double m_tick0 = env_.mono();
  if (phase_ != "active" || sup_.failed || !state_ || !state_->valid) {
    count_tick_skip();
    return;
  }
  const double c0 = env_.thread_cpu(), w0_ = env_.perf();
  const double now = env_.now();
  k_ += 1;
  const long k = k_;
  if (c_.test_throw_at_tick > 0 && k == c_.test_throw_at_tick)  // TEST ONLY (--test-throw-at-tick): the crash path
    throw std::runtime_error("test-only exception injected at tick " + std::to_string(k));
  const double t_meas = static_cast<double>(state_->t_sample_us) * 1e-6;
  const double odom_age = now - t_meas;
  const double acc_age = acc_buf_.empty() ? INFINITY : now - acc_buf_.back().t;
  bool stale_o, stale_a, trip;
  stale_.update(odom_age, acc_age, n2b_, stale_o, stale_a, trip);
  if (trip)
    sup_.fail(now, "stale", std::to_string(stale_.run) + " consecutive stale ticks (odometry age " +
                                fmt_f(odom_age, 3) + " s, ax/ay age " + fmt_f(acc_age, 3) + " s; limits " +
                                py_repr(c_.stale_odom) + ", " + py_repr(c_.stale_acc) + ")");
  if (stale_o) {
    L_tickx.add({static_cast<double>(k), now, t_meas, odom_age, acc_age, 1.0, 0.0, env_.thread_cpu() - c0, 0.0, 0.0,
                 0.0, 0.0, NAN, env_.perf() - w0_});
    return;
  }
  const auto ch = charge_.draw();
  const double charge_s = ch.first, charge = ch.second, c_up = T_HOST_PX4;
  const double t_apply = now + charge;
  // acc: the causal difference of the estimate's velocity over ~80 ms
  double t_old = vhist_.front().t;
  const double* v_old = vhist_.front().v;
  for (const auto& h : vhist_)
    if (h.t >= t_meas - 0.08) {
      t_old = h.t;
      v_old = h.v;
      break;
    }
  double acc[3] = {0.0, 0.0, 0.0};
  if (t_meas > t_old) {
    const double d = py_max(t_meas - t_old, 1e-3);
    for (int i = 0; i < 3; i++) acc[i] = (state_->vel[i] - v_old[i]) / d;
  }
  std::shared_ptr<const Plan> cur;
  {
    std::lock_guard<std::mutex> g(lock_);
    long best = 0;
    bool any = false;
    for (const auto& kv : plans_) {
      auto e = expected_.find(kv.first);
      const double ex = e == expected_.end() ? 1e9 : e->second;
      if (ex <= t_apply) {
        if (!any || kv.first > best) best = kv.first;
        any = true;
      }
    }
    if (any) cur = plans_[best].first;
  }
  double psp[3];
  if (cur) {
    double v_[3];
    cur->setpoint(t_apply, psp, v_);
  } else {
    const double dtl = t_apply - now - 0.0;  // - stream_lead
    for (int i = 0; i < 3; i++) psp[i] = last_sp_p_[i] + last_sp_v_[i] * dtl;
  }
  const double dt = t_apply - t_meas;
  Job job;
  X12& xm = job.x_meas;
  for (int i = 0; i < 3; i++) {
    xm[i] = state_->pos[i];
    xm[3 + i] = state_->vel[i];
    xm[9 + i] = psp[i];
  }
  xm[6] = acc[0];
  xm[7] = acc[1];
  xm[8] = 0.0;
  X12 xp;
  for (int i = 0; i < 3; i++) {
    xp[i] = xm[i] + xm[3 + i] * dt;
    xp[3 + i] = xm[3 + i] + xm[6 + i] * dt;
    xp[6 + i] = xm[6 + i];
    xp[9 + i] = psp[i];
  }
  double n2b_wall = 0.0;
  if (n2b_ && stale_a) {
    n2b_fallback_ += 1;
  } else if (n2b_) {
    const double w_ = env_.perf();
    X12 xn;
    const bool okn = n2b_x_pred(t_meas, t_apply, psp, xn);
    n2b_wall = env_.perf() - w_;
    if (!okn) {
      n2b_fallback_ += 1;
    } else {
      xp = xn;
      n2b_used_ += 1;
    }
  }
  job.xref.assign(NH * 12, 0.0);
  for (int i = 0; i < NH; i++) {
    const V3 p = ref::ref_p(ref_id_, t_apply - *active_t0_ + (i + 1) * TS);
    for (int j = 0; j < 3; j++) job.xref[i * 12 + j] = p[j];
  }
  bool busy;
  {
    std::lock_guard<std::mutex> g(lock_);
    expected_[k] = t_apply;
    busy = !inflight_.empty();
    if (!busy) {
      inflight_.insert(k);
      std::copy(seq_.u_curr, seq_.u_curr + NU, job.u_curr);
      std::copy(seq_.warm, seq_.warm + NH * NU, job.warm);
    }
  }
  if (busy) {
    overruns_ += 1;
    return;
  }
  job.k = k;
  job.t_tick = now;
  job.t_meas = t_meas;
  job.charge_solve = charge_s;
  job.charge = charge;
  job.t_apply = t_apply;
  job.x_pred = xp;
  job.m_tick0 = m_tick0;
  job.m_n2b = n2b_wall;
  // the tick sends the request itself (hil_link.RemoteSolver.send: _t_call, the text, _t0, sendall)
  job.m_call = env_.mono();
  const std::string text = request_text(seed_sent_ ? 0 : c_.seed, xp.data(), job.xref.data(), job.u_curr, job.warm);
  seed_sent_ = true;
  job.m_sent = env_.mono();
  link_.send(text);
  job.m_tick1 = env_.mono();
  post_(job);
  if (c_.tick_logs)
    L_tickx.add({static_cast<double>(k), now, t_meas, odom_age, acc_age, stale_a ? 1.0 : 0.0,
                 (n2b_ && !stale_a) ? 1.0 : 0.0, env_.thread_cpu() - c0, n2b_wall, 0.0, charge_s, c_up,
                 t_apply - t_meas, env_.perf() - w0_});
}

// ------------------------------------------------------------------------------------------------ the solve's end
void NodeCore::complete(const Job& job, const Reply& rep, double w0, double s0, double m_reply, double rtt) {
  if (!rep.ok) {  // SolveTimeout: no plan for k, the previous one is held
    {
      std::lock_guard<std::mutex> g(lock_);
      hil_timeouts_ += 1;
      hil_to_.insert(job.k);
      inflight_.erase(job.k);
    }
    L_hil.add({static_cast<double>(job.k), job.t_apply, w0, env_.mono(), 1.0, NAN, NAN, NAN});
    return;
  }
  const double t_comp = rep.t_compute_us * 1e-6, t_hw = rep.t_hw_us * 1e-6;
  L_hil.add({static_cast<double>(job.k), job.t_apply, w0, env_.mono(), 0.0, rtt, t_comp, t_hw});
  auto plan = std::make_shared<Plan>();
  plan->k = job.k;
  plan->t_apply = job.t_apply;
  std::copy(rep.useq, rep.useq + NH * NU, plan->useq);
  plan->J = rep.J;
  plan->states = solver_rollout(job.x_pred, plan->useq, consts_);
  const Diag diag = diagnostics(plan->useq, plan->states, c_.point);
  const double w1 = env_.mono(), s1 = env_.now();
  plan->make_tables(u_scale_);
  {
    std::lock_guard<std::mutex> g(lock_);
    seq_.update(plan->useq);  // (Python: before the rollout, outside the lock; read only after the discard below)
    plans_[job.k] = {plan, s1};
    inflight_.erase(job.k);
  }
  L_stages.add({static_cast<double>(job.k), job.m_tick0, job.m_n2b, job.m_tick1, w0, job.m_sent, m_reply,
                env_.mono(), rtt, t_comp, t_hw, job.m_call, rep.t_srv[0], rep.t_srv[1]});
  if (!c_.tick_logs) return;
  std::vector<double> row;
  row.reserve(546);
  row.push_back(static_cast<double>(job.k));
  row.push_back(job.t_apply);
  row.insert(row.end(), job.x_pred.begin(), job.x_pred.end());
  row.insert(row.end(), job.u_curr, job.u_curr + NU);
  row.insert(row.end(), job.warm, job.warm + NH * NU);
  row.insert(row.end(), plan->useq, plan->useq + NH * NU);
  row.insert(row.end(), job.xref.begin(), job.xref.end());
  for (int i = 0; i <= NH; i++)
    for (int j = 0; j < 3; j++) row.push_back(plan->states[i * 12 + j]);
  row.push_back(plan->J);
  L_solves.add(row.data(), static_cast<int>(row.size()));
  std::vector<double> tr = {static_cast<double>(job.k), job.t_tick, job.t_meas, job.charge_solve, job.charge,
                            job.t_apply, w0, w1, s0, s1, (s1 <= job.t_apply) ? 1.0 : 0.0, plan->J,
                            diag.infeasible_stage_frac, diag.w_min, diag.w_max, diag.pred_over_tilt,
                            diag.pred_max_tilt_deg};
  tr.insert(tr.end(), job.x_meas.begin(), job.x_meas.end());
  tr.insert(tr.end(), job.x_pred.begin(), job.x_pred.end());
  tr.insert(tr.end(), plan->useq, plan->useq + NU);
  L_ticks.add(tr.data(), static_cast<int>(tr.size()));
}

// ------------------------------------------------------------------------------------------------ HIL setpoint
std::optional<std::string> NodeCore::hil_setpoint(double now, double p[3], double v[3], double& yaw) {
  std::shared_ptr<const Plan> pl;
  long kd = 0;
  std::vector<long> ok;
  bool newly;
  std::string why;
  {
    std::lock_guard<std::mutex> g(lock_);
    std::vector<long> due;
    for (const auto& kv : expected_)
      if (kv.second <= now) due.push_back(kv.first);  // std::map: sorted
    if (due.empty()) return std::nullopt;
    kd = due.back();
    for (long kk : due) {
      auto it = plans_.find(kk);
      if (it != plans_.end() && it->second.second <= expected_[kk] + 1e-9) ok.push_back(kk);
    }
    if (!ok.empty()) {
      const long keep = ok.back();
      for (auto it = expected_.begin(); it != expected_.end() && it->first < keep;) it = expected_.erase(it);
      for (auto it = plans_.begin(); it != plans_.end() && it->first < keep;) it = plans_.erase(it);
    }
    newly = hil_counted_.count(kd) == 0;
    hil_counted_.insert(kd);
    why = hil_to_.count(kd) ? "timeout" : (plans_.count(kd) || inflight_.count(kd)) ? "late" : "skipped";
    if (!ok.empty()) pl = plans_[ok.back()].first;
    if (newly && (ok.empty() || ok.back() != kd) && plans_.count(kd)) hil_late_ += 1;
  }
  if (newly && (ok.empty() || ok.back() != kd)) {
    hil_missed_.insert(kd);
    long consec = 1;
    while (hil_missed_.count(kd - consec)) consec += 1;
    hil_max_consec_ = std::max(hil_max_consec_, consec);
    event("HIL miss k " + std::to_string(kd) + " (" + why + "), holding plan " +
          (ok.empty() ? std::string("None") : std::to_string(ok.back())) + "; " + std::to_string(consec) +
          " consecutive");
    if (consec >= c_.hil_max_consecutive) {
      missed_ += 1;
      sup_.deadline_missed(now, "HIL: " + std::to_string(consec) + " consecutive missed ticks (k " +
                                    std::to_string(kd) + ")");
      return std::string("missed");
    }
  }
  if (ok.empty()) return std::nullopt;
  pl->setpoint(now, p, v);
  yaw = NAN;
  return std::string("plan");
}

// ------------------------------------------------------------------------------------------------ the 50 Hz stream
void NodeCore::stream() {
  if (c_.dry) {
    stream_dry();
    return;
  }
  const double now = env_.now();
  const StatusIn* st = status_ ? &*status_ : nullptr;
  if (phase_ == "done") return;
  const bool valid = state_ && state_->valid;
  double x9[9];
  if (state_) {
    for (int i = 0; i < 3; i++) {
      x9[i] = state_->pos[i];
      x9[3 + i] = state_->ang[i];
      x9[6 + i] = state_->vel[i];
    }
  }
  const double mocap_age = mocap_capture_ ? now - *mocap_capture_ : INFINITY;
  const double odom_age = t_odom_recv_ ? now - *t_odom_recv_ : INFINITY;
  if (phase_ == "preflight") {
    if (valid && st && mocap_age < 0.1) {
      send(p_start_, nullptr, yaw_start_, 0);
      if (!phase_t0_) phase_t0_ = now;
      if (st->nav_state == NAV_STATE_OFFBOARD && st->arming_state == ARMING_STATE_ARMED) {
        armed_once_ = true;
        set_phase("takeoff");
      } else if (now - *phase_t0_ > 1.0 && env_.mono() - last_cmd_wall_ > 1.0 && !armed_once_) {
        last_cmd_wall_ = env_.mono();
        if (st->nav_state != NAV_STATE_OFFBOARD)
          cmd(CMD_DO_SET_MODE, 1.0, PX4_CUSTOM_MAIN_MODE_OFFBOARD);
        else if (st->pre_flight_checks_pass)
          cmd(CMD_COMPONENT_ARM_DISARM, 1.0);
      }
    }
    if (phase_t0_ && now - *phase_t0_ > 60.0) {
      finish("failed", "preflight: not armed in Offboard within 60 s (nav_state " +
                           (st ? std::to_string(st->nav_state) : std::string("None")) + ", checks " +
                           (st ? std::string(st->pre_flight_checks_pass ? "True" : "False") : std::string("None")) +
                           ")");
    } else if (!phase_t0_ && env_.mono() - t_wall0_ > 240.0) {
      finish("failed", std::string("preflight: no valid state / status / fresh mocap after 240 s wall (valid ") +
                           (valid ? "True" : "False") + ", status " + (st ? "True" : "False") + ", mocap age " +
                           fmt_f(mocap_age, 3) + ")");
    }
    return;
  }
  const std::string action = sup_.check_lean(now, phase_, valid ? x9 : nullptr, valid, mocap_age, odom_age);
  if ((phase_ == "takeoff" || phase_ == "hover_start" || phase_ == "active" || phase_ == "hold_end") && st &&
      st->arming_state != ARMING_STATE_ARMED) {
    sup_.fail(now, "disarmed", "disarmed by PX4 in " + phase_);
    std::string r;
    for (size_t i = 0; i < sup_.reasons.size(); i++) r += (i ? "; " : "") + sup_.reasons[i];
    finish("failed", r);
    return;
  }
  if (action != "ok" && phase_ != "land") {
    if (!has_hold_) {
      has_hold_ = true;
      for (int i = 0; i < 3; i++) hold_p_[i] = valid ? x9[i] : p_start_[i];
      hold_yaw_ = valid ? x9[5] : yaw_start_;
      event("supervisor: " + sup_.reasons[0]);
    }
    if (action == "hold") {
      static const double Z3[3] = {0, 0, 0};
      send(hold_p_, Z3, hold_yaw_, 2);
      return;
    }
    set_phase("land");
  }
  if (phase_ == "land") {
    if (!land_sent_) {
      cmd(CMD_NAV_LAND);
      land_sent_ = true;
    }
    if (landed_.value_or(false) && st && st->arming_state == ARMING_STATE_DISARMED) {
      std::string r;
      for (size_t i = 0; i < sup_.reasons.size(); i++) r += (i ? "; " : "") + sup_.reasons[i];
      finish(sup_.failed ? "failed" : "complete", r);
    } else if (now - *phase_t0_ > 40.0) {
      finish("incomplete", "landing not confirmed");
    }
    return;
  }
  const double t_ph = now - *phase_t0_;
  static const double Z3[3] = {0, 0, 0};
  if (phase_ == "takeoff") {
    send(p_start_, nullptr, yaw_start_, 0);
    bool ok = false;
    if (valid) {
      const double d0 = x9[0] - p_start_[0], d1 = x9[1] - p_start_[1], d2 = x9[2] - p_start_[2];
      const double n_p = np_norm3(d0, d1, d2);  // np.linalg.norm (OpenBLAS ddot; per architecture, pyarith.hpp)
      const double n_v = np_norm3(x9[6], x9[7], x9[8]);
      ok = n_p < SETTLE_POS && n_v < SETTLE_VEL;
    }
    if (ok)
      settle_since_ = (settle_since_ && *settle_since_ != 0.0) ? *settle_since_ : now;  // (settle_since or now)
    else
      settle_since_.reset();
    if (settle_since_ && now - *settle_since_ >= SETTLE_HOLD)
      set_phase("hover_start");
    else if (t_ph > TAKEOFF_MAX)
      sup_.fail(now, "takeoff", "did not settle at the start point");
    return;
  }
  if (phase_ == "hover_start") {
    send(p_start_, Z3, yaw_start_, 0);
    if (t_ph >= HOVER_START_S) {
      active_t0_ = now;
      set_phase("active");
    }
    return;
  }
  if (phase_ == "active") {
    const double ta = now - *active_t0_;
    if (ta >= ref::DURATION) {  // active_s = REF.DURATION
      const V3 pe = ref::ref_p(ref_id_, ref::DURATION);
      for (int i = 0; i < 3; i++) end_p_[i] = pe[i];
      end_yaw_ = yaw_at(ref::DURATION);
      set_phase("hold_end");
    } else {
      double p[3], v[3], yw;
      const auto sp = hil_setpoint(now, p, v, yw);
      if (!sp) {
        send(p_start_, Z3, yaw_start_, 0);
      } else if (*sp == "missed") {
        for (int i = 0; i < 3; i++) hold_p_[i] = valid ? x9[i] : p_start_[i];
        hold_yaw_ = valid ? x9[5] : yaw_start_;
        has_hold_ = true;
        event("supervisor: " + sup_.reasons[0]);
        send(hold_p_, Z3, hold_yaw_, 2);
      } else {
        if (!std::isfinite(yw)) yw = yaw_at(now - *active_t0_);
        send(p, v, yw, 1);
      }
      return;
    }
  }
  if (phase_ == "hold_end") {
    send(end_p_, Z3, end_yaw_, 0);
    if (now - *phase_t0_ >= HOLD_END_S) set_phase("land");
  }
}

// ------------------------------------------------------------------------------------------------ dry mode (step 4)
// go-step4-readiness 3.2. The real tick (N2b, the request, the solve, the plan) on whatever state arrives; when the
// state is invalid or stale (indoors without mocap EKF2 has no horizontal position) the request is built from a fixed
// hover state at the reference start (the PSO solve's cost does not depend on its input: the timing stays valid) and
// the tick is labelled in the dry log. The reference repeats (its time modulo its duration). No supervisor action.
void NodeCore::tick_dry() {
  const double m_tick0 = env_.mono();
  if (phase_ != "dry" || !active_t0_) {
    count_tick_skip();
    return;
  }
  const double c0 = env_.thread_cpu(), w0_ = env_.perf();
  const double now = env_.now();
  k_ += 1;
  const long k = k_;
  const bool valid = state_ && state_->valid;
  const double t_meas = state_ ? static_cast<double>(state_->t_sample_us) * 1e-6 : NAN;
  const double odom_age = state_ ? now - t_meas : INFINITY;
  const double acc_age = acc_buf_.empty() ? INFINITY : now - acc_buf_.back().t;
  bool stale_o, stale_a, trip;
  stale_.update(odom_age, acc_age, n2b_, stale_o, stale_a, trip);
  if (trip && !sup_.failed)
    sup_.fail(now, "stale", std::to_string(stale_.run) + " consecutive stale ticks (dry: logged, not enforced)");
  const bool fixed = !valid || stale_o || vhist_.empty();
  const auto ch = charge_.draw();
  const double charge_s = ch.first, charge = ch.second, c_up = T_HOST_PX4;
  const double t_apply = now + charge;
  Job job;
  X12& xm = job.x_meas;
  X12 xp;
  double n2b_wall = 0.0;
  if (fixed) {  // the fixed hover state at the reference start: p = p_sp = p_start, v = a = 0
    for (int i = 0; i < 3; i++) {
      xm[i] = p_start_[i];
      xm[3 + i] = 0.0;
      xm[6 + i] = 0.0;
      xm[9 + i] = p_start_[i];
    }
    xp = xm;
  } else {  // as tick()
    double t_old = vhist_.front().t;
    const double* v_old = vhist_.front().v;
    for (const auto& h : vhist_)
      if (h.t >= t_meas - 0.08) {
        t_old = h.t;
        v_old = h.v;
        break;
      }
    double acc[3] = {0.0, 0.0, 0.0};
    if (t_meas > t_old) {
      const double d = py_max(t_meas - t_old, 1e-3);
      for (int i = 0; i < 3; i++) acc[i] = (state_->vel[i] - v_old[i]) / d;
    }
    std::shared_ptr<const Plan> cur;
    {
      std::lock_guard<std::mutex> g(lock_);
      long best = 0;
      bool any = false;
      for (const auto& kv : plans_) {
        auto e = expected_.find(kv.first);
        const double ex = e == expected_.end() ? 1e9 : e->second;
        if (ex <= t_apply) {
          if (!any || kv.first > best) best = kv.first;
          any = true;
        }
      }
      if (any) cur = plans_[best].first;
    }
    double psp[3];
    if (cur) {
      double v_[3];
      cur->setpoint(t_apply, psp, v_);
    } else {
      for (int i = 0; i < 3; i++) psp[i] = last_sp_p_[i] + last_sp_v_[i] * (t_apply - now);
    }
    const double dt = t_apply - t_meas;
    for (int i = 0; i < 3; i++) {
      xm[i] = state_->pos[i];
      xm[3 + i] = state_->vel[i];
      xm[9 + i] = psp[i];
    }
    xm[6] = acc[0];
    xm[7] = acc[1];
    xm[8] = 0.0;
    for (int i = 0; i < 3; i++) {
      xp[i] = xm[i] + xm[3 + i] * dt;
      xp[3 + i] = xm[3 + i] + xm[6 + i] * dt;
      xp[6 + i] = xm[6 + i];
      xp[9 + i] = psp[i];
    }
    if (n2b_ && !stale_a) {
      const double w_ = env_.perf();
      X12 xn;
      const bool okn = n2b_x_pred(t_meas, t_apply, psp, xn);
      n2b_wall = env_.perf() - w_;
      if (okn) {
        xp = xn;
        n2b_used_ += 1;
      } else {
        n2b_fallback_ += 1;
      }
    } else if (n2b_) {
      n2b_fallback_ += 1;
    }
  }
  const double tr = std::fmod(t_apply - *active_t0_, ref::DURATION);  // the reference repeats
  job.xref.assign(NH * 12, 0.0);
  for (int i = 0; i < NH; i++) {
    const V3 p = ref::ref_p(ref_id_, tr + (i + 1) * TS);
    for (int j = 0; j < 3; j++) job.xref[i * 12 + j] = p[j];
  }
  L_dry.add({static_cast<double>(k), now, fixed ? 1.0 : 0.0, valid ? 1.0 : 0.0, odom_age, acc_age, t_meas});
  bool busy;
  {
    std::lock_guard<std::mutex> g(lock_);
    expected_[k] = t_apply;
    busy = !inflight_.empty();
    if (!busy) {
      inflight_.insert(k);
      std::copy(seq_.u_curr, seq_.u_curr + NU, job.u_curr);
      std::copy(seq_.warm, seq_.warm + NH * NU, job.warm);
    }
  }
  if (busy) {
    overruns_ += 1;
    return;
  }
  job.k = k;
  job.t_tick = now;
  job.t_meas = fixed ? now : t_meas;
  job.charge_solve = charge_s;
  job.charge = charge;
  job.t_apply = t_apply;
  job.x_pred = xp;
  job.m_tick0 = m_tick0;
  job.m_n2b = n2b_wall;
  job.m_call = env_.mono();
  const std::string text = request_text(seed_sent_ ? 0 : c_.seed, xp.data(), job.xref.data(), job.u_curr, job.warm);
  seed_sent_ = true;
  job.m_sent = env_.mono();
  link_.send(text);
  job.m_tick1 = env_.mono();
  post_(job);
  if (c_.tick_logs)
    L_tickx.add({static_cast<double>(k), now, t_meas, odom_age, acc_age, stale_a ? 1.0 : 0.0,
                 (n2b_ && !stale_a && !fixed) ? 1.0 : 0.0, env_.thread_cpu() - c0, n2b_wall, 0.0, charge_s, c_up,
                 t_apply - (fixed ? now : t_meas), env_.perf() - w0_});
}

// The 50 Hz stream in dry mode: the plan in force (or the start point) as in flight, never a command, the supervisor's
// checks logged, the run ended after --dry-duration through the normal path.
void NodeCore::stream_dry() {
  const double now = env_.now();
  if (phase_ == "done") return;
  if (phase_ != "dry") {
    active_t0_ = now;
    dry_t0_ = now;
    set_phase("dry");
    event("DRY MODE: no vehicle_command publisher, no arming, no Offboard request; setpoints stream at 50 Hz with "
          "timestamp 0 (PX4 stamps reception) and a sequence number in yawspeed and, modulo 16, in "
          "offboard_control_mode flags; for " + py_repr(c_.dry_duration) +
          " s");
  }
  if (now - *dry_t0_ >= c_.dry_duration) {
    finish("complete", "dry run: " + py_repr(c_.dry_duration) + " s");
    return;
  }
  const bool valid = state_ && state_->valid;
  double x9[9];
  if (state_)
    for (int i = 0; i < 3; i++) {
      x9[i] = state_->pos[i];
      x9[3 + i] = state_->ang[i];
      x9[6 + i] = state_->vel[i];
    }
  const double mocap_age = mocap_capture_ ? now - *mocap_capture_ : INFINITY;
  const double odom_age = t_odom_recv_ ? now - *t_odom_recv_ : INFINITY;
  sup_.check_lean(now, "active", valid ? x9 : nullptr, valid, mocap_age, odom_age);  // logged, not enforced
  if (sup_.failed && !dry_sup_reported_) {
    dry_sup_reported_ = true;
    event("supervisor (dry: logged, not enforced): " + sup_.reasons[0]);
  }
  static const double Z3[3] = {0, 0, 0};
  double p[3], v[3], yw;
  const auto sp = hil_setpoint(now, p, v, yw);
  if (!sp) {
    send(p_start_, Z3, yaw_start_, 0);
  } else if (*sp == "missed") {  // (a deadline stop in flight; here the previous setpoint is held)
    double pp[3], vv[3];
    for (int i = 0; i < 3; i++) {
      pp[i] = last_sp_p_[i];
      vv[i] = last_sp_v_[i];
    }
    send(pp, vv, yaw_at(std::fmod(now - *active_t0_, ref::DURATION)), 2);
  } else {
    send(p, v, yaw_at(std::fmod(now - *active_t0_, ref::DURATION)), 1);
  }
}

// ------------------------------------------------------------------------------------------------ summary
std::string NodeCore::summary_json(const std::string& extra) const {
  std::ostringstream o;
  auto J = [](double v) { return Json::num(v); };
  auto S = [](const std::string& v) { return Json::esc(v); };
  o << "{\n \"node\": \"x500_cpp_node\",\n";
  o << " \"result\": ";
  if (result_)
    o << "{\"outcome\": " << S(result_->first) << ", \"reason\": " << S(result_->second) << "}";
  else
    o << "null";
  std::lock_guard<std::mutex> evg(ev_m_);
  o << ",\n \"events\": [";
  for (size_t i = 0; i < events_.size(); i++) {
    const auto& e = events_[i];
    o << (i ? ",\n  " : "\n  ") << "{\"event\": " << S(e.name) << ", \"t_sim\": " << J(e.t_sim)
      << ", \"wall\": " << J(e.wall) << ", \"phase\": " << S(e.phase) << "}";
  }
  o << "],\n \"supervisor\": {\"failed\": " << (sup_.failed ? "true" : "false") << ", \"reasons\": [";
  for (size_t i = 0; i < sup_.reasons.size(); i++) o << (i ? ", " : "") << S(sup_.reasons[i]);
  o << "], \"counts\": {";
  for (size_t i = 0; i < sup_.counts.size(); i++)
    o << (i ? ", " : "") << S(sup_.counts[i].first) << ": " << sup_.counts[i].second;
  o << "}, \"min_fence_margin\": " << J(sup_.min_fence_margin) << ", \"min_safety_margin\": "
    << J(sup_.min_safety_margin) << ", \"max_tilt_deg\": " << J(sup_.max_tilt_deg) << "},\n";
  o << " \"nmpc\": {\"ticks\": " << k_ << ", \"missed_deadlines\": " << missed_ << ", \"overruns_skipped\": "
    << overruns_ << ", \"solves\": " << L_ticks.total_rows() << ", \"ticks_outside_phase\": {\"before\": "
    << tick_skip_before_ << ", \"after\": " << tick_skip_after_ << ", \"in_phase\": " << tick_skip_in_phase_ << "}},\n";
  o << " \"hil_counts\": {\"backend\": " << S(hil_backend) << ", \"model\": " << S(hil_model)
    << ", \"config\": " << hil_config << ", \"ticks\": " << k_ << ", \"missed_ticks\": " << hil_missed_.size()
    << ", \"timeouts\": " << hil_timeouts_ << ", \"late_after_t_apply\": " << hil_late_
    << ", \"max_consecutive_missed\": " << hil_max_consec_ << "},\n";
  o << " \"state_est_ticks\": " << (n2b_ ? "{\"n2b\": " + std::to_string(n2b_used_) + ", \"fallback\": " +
                                               std::to_string(n2b_fallback_) + "}"
                                         : std::string("null"))
    << ",\n";
  o << " \"staleness_counts\": {\"odom\": " << stale_.c_odom << ", \"acc\": " << stale_.c_acc
    << ", \"consecutive_max\": " << stale_.c_consec_max << "},\n";
  o << " \"start\": [" << J(p_start_[0]) << ", " << J(p_start_[1]) << ", " << J(p_start_[2]) << ", "
    << J(yaw_start_) << "],\n";
  o << " \"active_t0\": " << (active_t0_ ? J(*active_t0_) : std::string("null")) << ",\n";
  o << " \"net_contacts\": {\"n_samples\": " << contacts_.size() << ", \"first\": "
    << (contacts_.empty() ? std::string("null")
                          : "[" + J(contacts_[0].first) + ", " + S(contacts_[0].second) + "]")
    << "},\n";
  const char* gk[2] = {"callback", "stream"};
  o << " \"gaps\": {";
  for (int k = 0; k < 2; k++) {
    o << (k ? ", " : "") << S(gk[k]) << ": {";
    size_t i = 0;
    for (const auto& kv : gap_[k])
      o << (i++ ? ", " : "") << S(kv.first) << ": {\"gap_ms\": " << J(kv.second[0]) << ", \"wall\": "
        << J(kv.second[1]) << ", \"t_sim\": " << J(kv.second[2]) << ", \"phase\": " << S(kv.first) << "}";
    o << "}";
  }
  o << "},\n \"first_callback_wall\": " << (first_cb_wall_ ? J(*first_cb_wall_) : std::string("null")) << ",\n";
  o << " \"rss_points\": {";
  size_t i = 0;
  for (const auto& kv : rss_points_)
    o << (i++ ? ", " : "") << S(kv.first) << ": {\"rss_kb\": " << kv.second.rss_kb
      << ", \"t_sim\": " << J(kv.second.t_sim) << ", \"gc_freeze_count\": 0}";
  o << "},\n \"logs\": {";
  {
    const auto ls = const_cast<NodeCore*>(this)->logs();
    for (size_t j = 0; j < ls.size(); j++)
      o << (j ? ", " : "") << Json::esc(ls[j]->name) << ": {\"rows\": " << ls[j]->total_rows()
        << ", \"dropped_rows\": " << ls[j]->dropped_rows() << ", \"bounded_chunk_rows\": "
        << (ls[j]->bounded() ? ls[j]->capacity_values() / ls[j]->cols : 0) << ", \"hwm_rows\": " << ls[j]->hwm_rows()
        << "}";
  }
  o << "},\n \"events_dropped\": " << events_dropped_ << ", \"events_cap\": " << (c_.chunked_logs ? EVENTS_CAP : 0);
  o << ",\n \"ignored_flags\": [";
  for (size_t j = 0; j < c_.ignored.size(); j++) o << (j ? ", " : "") << S(c_.ignored[j]);
  o << "]" << extra << "\n}\n";
  return o.str();
}

}  // namespace x500

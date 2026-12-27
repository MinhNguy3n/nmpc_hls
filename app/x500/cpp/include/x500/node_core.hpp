// The vehicle node's core (arena_node.py, --mode px4cl --remote ... --lean-callbacks, one configuration): no ROS, no
// threads, no I/O; times come from Env, messages leave through Out, the request through Link. The plan store (plans,
// expected t_apply, the in-flight set, the sequencer) is guarded by one mutex: the shell's solver thread calls
// complete(); everything else runs on the executor thread. docs/x500/cpp_node_plan.md section 2.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "x500/logbuf.hpp"
#include "x500/model.hpp"
#include "x500/plan.hpp"
#include "x500/vehicle.hpp"

namespace x500 {

constexpr double STREAM_HZ = 50.0, HOVER_START_S = 3.0, HOLD_END_S = 3.0;
constexpr double SETTLE_POS = 0.10, SETTLE_VEL = 0.10, SETTLE_HOLD = 1.0, TAKEOFF_MAX = 30.0;
constexpr double T_HOST_PX4 = 0.004;
// px4_iface
constexpr int CMD_DO_SET_MODE = 176, CMD_COMPONENT_ARM_DISARM = 400, CMD_NAV_LAND = 21;
constexpr double PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6.0;
constexpr int NAV_STATE_OFFBOARD = 14, ARMING_STATE_DISARMED = 1, ARMING_STATE_ARMED = 2;
extern const char* const PHASES[8];  // + "dry" (the C++ node's --dry mode only)

struct Config {
  std::string ref = "R1", yaw_mode = "tangent", px4cl_point = "mockup_s5a", state_est = "node";
  long seed = 1;
  long weights = 1;
  Point point;
  bool ref_start = false;
  std::optional<double> charge_fixed;
  std::string charge_mode = "board_distribution";
  double stale_odom = 0.030, stale_acc = 0.080;
  long stale_ticks = 3;
  long hil_max_consecutive = 3;
  double hil_max_miss_frac = 0.01, remote_deadline = 0.05, wall_limit = 900.0;
  std::string remote, remote_model, out, gt_topic = "/model/x500_sniff_mocap_0/odometry_gt";
  bool gt_off = false, system_time = false, tick_logs = true, gc_pause_active = false, lean_callbacks = false;
  bool chunked_logs = false;      // the node: bounded log chunks taken by a writer thread (the harness: all in memory)
  long test_throw_at_tick = 0;    // TEST ONLY (--test-throw-at-tick K): tick K throws (the crash-path test)
  // go-step4-readiness 3.2: --dry streams setpoints and runs the real tick for --dry-duration s, never arms, never
  // requests Offboard, sends no vehicle_command (the shell creates no publisher); the supervisor is logged only
  bool dry = false;
  double dry_duration = 300.0;
  std::vector<std::string> ignored;  // accepted Python flags that change nothing here
  // NMPC 2027 (plan Task 4): --mode sqp = the SQP backend in this process (SqpLink) instead of the remote PL server;
  // --variant A|B, --conv (the converged arm, B only), --sqp-weights NAME (a set of nmpc27_gen.hpp / weights.json)
  std::string mode = "px4cl", sqp_variant = "B", sqp_weights;
  bool sqp_conv = false;
};
// The Python node's flags (the C3N-F2 subset); throws std::invalid_argument on anything outside it.
// allow_drawn: the harness only (the charge then comes from the tape).
Config parse_args(const std::vector<std::string>& args, bool allow_drawn = false);
// params/px4cl_points/<name>.json -> Point (the numbers read by strtod, as json.loads reads them)
Point load_point(const std::string& json_path);

struct Env {
  virtual ~Env() = default;
  virtual double now() = 0;         // the node's time (s): ROS time ns * 1e-9
  virtual double mono() = 0;        // time.monotonic()
  virtual double thread_cpu() = 0;  // time.thread_time()
  virtual double perf() = 0;        // time.perf_counter()
  virtual void info(const std::string& msg) = 0;
  virtual long rss_kb() = 0;        // -1: none
};

struct SetpointMsg {
  uint64_t timestamp = 0;
  float position[3], velocity[3], acceleration[3], jerk[3];
  float yaw = 0, yawspeed = 0;
};
struct OcmMsg {
  uint64_t timestamp = 0;
  bool position = false, velocity = false, acceleration = false, attitude = false, body_rate = false,
       thrust_and_torque = false, direct_actuator = false;
};
struct CommandMsg {
  uint64_t timestamp = 0;
  uint32_t command = 0;
  float param1 = 0, param2 = 0;
  uint8_t target_system = 1, target_component = 1, source_system = 1, source_component = 1;
  bool from_external = true;
};
struct Out {
  virtual ~Out() = default;
  virtual void setpoint(const SetpointMsg& m) = 0;
  virtual void offboard_mode(const OcmMsg& m) = 0;
  virtual void command(const CommandMsg& m) = 0;
};
struct Link {
  virtual ~Link() = default;
  virtual void send(const std::string& text) = 0;  // the request line (bytes as sent)
};
struct ChargeSource {
  virtual ~ChargeSource() = default;
  virtual std::pair<double, double> draw() = 0;  // (solve part, total)
};
struct FixedCharge : ChargeSource {
  double s;
  explicit FixedCharge(double v) : s(v) {}
  std::pair<double, double> draw() override { return {s, s + T_HOST_PX4}; }  // ChargedDelay fixed_max
};

struct Job {
  long k = 0;
  double t_tick = 0, t_meas = 0, charge_solve = 0, charge = 0, t_apply = 0, m_tick0 = 0, m_n2b = 0, m_tick1 = 0;
  double m_call = NAN, m_sent = NAN;
  X12 x_meas{}, x_pred{};
  std::vector<double> xref;  // NH x 12
  double u_curr[NU] = {}, warm[NH * NU] = {};
};

struct StatusIn {
  long nav_state = 0, arming_state = 0;
  bool failsafe = false, pre_flight_checks_pass = false;
  long system_id = 1, component_id = 1;  // the vehicle's own (go-step4-readiness 3.1): the commands' target
  uint64_t timestamp = 0;                // (us, as received; the rx log)
};
struct LposIn {
  uint64_t timestamp = 0, timestamp_sample = 0;
  double ax = 0, ay = 0, az = 0;
};
struct GtIn {
  double stamp = 0, p[3] = {}, q[4] = {};  // q: w x y z
};
struct TimesyncIn {
  double timestamp = 0, remote_timestamp = 0, observed_offset = 0, estimated_offset = 0, round_trip_time = 0;
};

class NodeCore {
 public:
  NodeCore(const Config& cfg, Env& env, Out& out, Link& link, ChargeSource& charge, std::function<void(Job)> post);

  // ---- executor thread
  void callback_mark();  // every callback's entry (the stall report)
  void on_odom(const OdomIn& m);
  void on_lpos(const LposIn& m);
  void on_status(const StatusIn& m);
  void on_land(bool landed, uint64_t timestamp = 0);
  void on_fs(bool offboard_lost, bool local_position_invalid, uint64_t timestamp = 0);
  void on_mocap(int64_t sec, int64_t nanosec);
  void on_gt(const GtIn& m);
  void on_timesync(const TimesyncIn& m);
  void tick();
  void stream();
  void event(const std::string& name);
  // (go-session0-fixes 2.2) the solver thread ended with an error: logged as an event; in dry mode the run ends as
  // failed (the node's own failure; the supervisor is not enforced there). In flight the supervisor acts as before.
  // Called on the executor thread by the shell (the harness: --solver-dead-at).
  void solver_died(const std::string& why);
  void set_phase(const std::string& ph);
  void finish(const std::string& outcome, const std::string& reason = "");
  void set_wall0(double w) { t_wall0_ = w; }
  // the profiling replay's go_active (node_replay.Driver.go_active): stream rows before active, armed/offboard
  void replay_go_active(const std::vector<std::vector<double>>& stream0, double t_active);

  // ---- solver thread (or the harness, synchronously): the reply to job k; w0, s0 = the job's start (mono, now)
  void complete(const Job& job, const Reply& rep, double w0, double s0, double m_reply, double rtt);

  const std::string& phase() const { return phase_; }
  bool done() const { return phase_ == "done"; }
  std::string summary_json(const std::string& extra) const;
  void drain_events(std::string& out);  // the writer thread: the events not yet written, one JSON object per line  // node_summary.json (the adapter builds arena.json)
  std::vector<Log*> logs();
  long ticks() const { return k_; }

  // HIL link identity (set by the shell after the config line)
  std::string hil_backend = "?", hil_model = "?", hil_config = "[]";

 private:
  std::optional<std::string> hil_setpoint(double now, double p[3], double v[3], double& yaw);  // nullopt / "missed"
  bool n2b_x_pred(double t_meas, double t_apply, const double psp[3], X12& out);
  void tick_dry();
  void stream_dry();
  void send(const double p_enu[3], const double* v_enu, double yaw_enu, int source);
  void cmd(int c, double p1 = 0.0, double p2 = 0.0);
  void gap_mark(int kind);
  void stream_push(const double* row);
  int phase_index() const;

  Config c_;
  Env& env_;
  Out& out_;
  Link& link_;
  ChargeSource& charge_;
  std::function<void(Job)> post_;
  Consts consts_;
  V3 u_scale_;
  ref::Id ref_id_;
  bool n2b_;
  bool yaw_const_;  // NMPC 2027: --yaw-mode constant (R3): references.ref_yaw(..., "constant") = pi / 2
  double yaw_at(double t) const { return yaw_const_ ? PI / 2 : ref::ref_yaw(ref_id_, t); }

  // state (executor thread)
  std::optional<State> state_;
  YawUnwrapper unwrap_;
  std::optional<double> t_odom_recv_, mocap_capture_;
  std::optional<StatusIn> status_;
  std::optional<bool> landed_, fs_offboard_lost_;
  Supervisor sup_;
  StaleGuard stale_;
  std::string phase_ = "preflight";
  std::optional<double> phase_t0_;
  struct Event {
    std::string name;
    double t_sim, wall;
    std::string phase;
  };
  std::vector<Event> events_;
  size_t events_dropped_ = 0;
  static constexpr double CHUNK_S = 120.0;      // the bounded chunks' capacity in seconds (go-session0-logging 3.1)
  static constexpr size_t EVENTS_CAP = 20000;   // the node's events, reserved at start (a 300 s run: < 7000 worst case)
  mutable std::mutex ev_m_;  // events_: appended by the executor, drained by the writer
  size_t ev_flushed_ = 0;
  struct StreamRow {
    double t, p[3], v[3];
  };
  std::deque<StreamRow> stream_ring_;  // the last 40 stream rows (N2b)
  size_t stream_count_ = 0;
  std::optional<std::pair<std::string, std::string>> result_;
  bool has_hold_ = false;
  double hold_p_[3] = {}, hold_yaw_ = 0;
  bool land_sent_ = false, armed_once_ = false;
  double last_cmd_wall_ = 0.0;
  std::optional<double> settle_since_, active_t0_;
  double end_p_[3] = {}, end_yaw_ = 0;
  double p_start_[3], yaw_start_;
  double last_sp_p_[3], last_sp_v_[3];
  double t_wall0_ = 0.0;
  struct VH {
    double t, v[3];
  };
  std::deque<VH> vhist_;  // <= 40
  struct PH {
    double t, p[3], v[3];
  };
  std::deque<PH> phist_;  // <= 100
  struct AB {
    double t, a[3];
  };
  std::deque<AB> acc_buf_;  // <= 100
  long n2b_used_ = 0, n2b_fallback_ = 0;
  long k_ = 0, missed_ = 0, overruns_ = 0;
  // Tick-timer firings tick() returns from without a tick (go session0-tickcount 3): the phase before the run (dry:
  // before the first stream call starts the dry phase; flight: preflight, takeoff, hover_start), after it (dry: done;
  // flight: hold_end, land, done), and, flight only, in the active phase with the supervisor failed or no valid state.
  // counts.csv's tick-timer count = k_ + the three. Reported in node_summary.json, nmpc.ticks_outside_phase.
  long tick_skip_before_ = 0, tick_skip_after_ = 0, tick_skip_in_phase_ = 0;
  void count_tick_skip();
  long hil_timeouts_ = 0, hil_late_ = 0, hil_max_consec_ = 0;
  std::set<long> hil_missed_, hil_counted_, hil_to_;
  std::vector<std::pair<double, std::string>> contacts_;
  bool seed_sent_ = false;
  bool body_frame_reported_ = false;
  std::optional<double> dry_t0_;
  bool dry_sup_reported_ = false;
  uint64_t dry_seq_ = 0;
  long cmd_target_sys_ = -1, cmd_target_comp_ = -1;  // the last target of a vehicle_command (logged on change)
  long dry_status_sys_ = -1, dry_status_comp_ = -1;  // dry: the vehicle ID from vehicle_status, logged on change
  // the stall report: per kind (0 callback, 1 stream), per phase: (gap_ms, wall, t_sim, phase)
  std::optional<double> gap_last_[2];
  std::map<std::string, std::array<double, 3>> gap_[2];
  std::optional<double> first_cb_wall_;
  struct RssPoint {
    long rss_kb;
    double t_sim;
  };
  std::map<std::string, RssPoint> rss_points_;

  // the plan store (both threads)
  mutable std::mutex lock_;
  std::map<long, std::pair<std::shared_ptr<const Plan>, double>> plans_;  // k -> (plan, ready sim time)
  std::map<long, double> expected_;
  std::set<long> inflight_;
  Sequencer seq_;

 public:
  // logs: the Python node's columns (arena.json log_columns). odom_raw: the raw fields, converted by the adapter.
  Log L_odom_raw, L_stream, L_ticks, L_status, L_fs, L_solves, L_tickx, L_lpos, L_timesync, L_mocap, L_stages, L_hil,
      L_gt, L_uplink;
  // go-step4-readiness 3.3: every status / land / failsafe / timesync message received (t_recv, mono, topic, its
  // timestamp in s); and the dry mode's per-tick input label
  Log L_rx, L_dry;
};

}  // namespace x500

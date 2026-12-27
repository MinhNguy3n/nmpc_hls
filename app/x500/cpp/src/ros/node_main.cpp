// x500_node: the rclcpp shell around the node core (docs/x500/cpp_node_plan.md section 2). The same flags as
// arena_node.py for the one ported configuration (--mode px4cl --remote HOST:PORT ...), plus --points-dir DIR.
// Threads: the executor thread (every subscription and both timers: the core's state is touched by it only) and the
// solver thread (reads the server's reply, rolls the plan out, hands it over under the plan-store mutex). rclcpp's
// /clock subscription runs on its own clock thread (NodeOptions use_clock_thread, the default).
// Logs (go-cpp-board 2.1): a writer thread appends every log's rows to OUT/raw/<log>.f64 each second (raw/logs.json:
// the columns), the events to raw/events.jsonl and the threads' CPU to raw/threads.csv; a kill loses at most the last
// second. At exit (normal, SIGINT/SIGTERM through rclcpp's handler, or an exception, whose text is recorded): the
// last flush and node_summary.json. Then app/x500/sitl/cpp_arena.py OUT builds the Python node's layout.
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <ctime>
#include <deque>
#include <dirent.h>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <type_traits>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/failsafe_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include "x500/node_core.hpp"
#include "x500/solver_link.hpp"
#include "x500/tcp_link.hpp"
#if X500_SQP
#include "x500/sqp_link.hpp"
#endif

using namespace x500;
using px4_msgs::msg::FailsafeFlags;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TimesyncStatus;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;

namespace {

double clk(clockid_t id) {
  timespec ts;
  clock_gettime(id, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}
double mono_s() { return clk(CLOCK_MONOTONIC); }

// px4_iface.msg_topic: "<base>_v<N>" for MESSAGE_VERSION N > 0
template <class T, class = void>
struct MsgVersion {
  static constexpr uint32_t v = 0;
};
template <class T>
struct MsgVersion<T, std::void_t<decltype(T::MESSAGE_VERSION)>> {
  static constexpr uint32_t v = T::MESSAGE_VERSION;
};
template <class T>
std::string topic(const std::string& base) {
  return MsgVersion<T>::v ? base + "_v" + std::to_string(MsgVersion<T>::v) : base;
}

long rss_kb() {
  std::ifstream f("/proc/self/statm");
  long a, b;
  if (!(f >> a >> b)) return -1;
  return b * (sysconf(_SC_PAGE_SIZE) / 1024);
}

// a "Key:   N kB" line of /proc/meminfo or /proc/self/status (go-session0-logging 3.1, 3.2); -1 if absent
long proc_kb(const char* file, const std::string& key) {
  std::ifstream f(file);
  std::string line;
  while (std::getline(f, line)) {
    if (line.compare(0, key.size() + 1, key + ":") != 0) continue;
    return std::atol(line.c_str() + key.size() + 1);
  }
  return -1;
}
long meminfo_kb(const std::string& key) { return proc_kb("/proc/meminfo", key); }
long status_kb(const std::string& key) { return proc_kb("/proc/self/status", key); }

// cpuidle per CPU and state: name -> (disabled, usage)
std::map<std::string, std::map<std::string, std::pair<bool, long>>> cpuidle() {
  std::map<std::string, std::map<std::string, std::pair<bool, long>>> out;
  for (int c = 0; c < 256; c++) {
    const std::string cd = "/sys/devices/system/cpu/cpu" + std::to_string(c) + "/cpuidle";
    for (int s = 0; s < 16; s++) {
      const std::string sd = cd + "/state" + std::to_string(s);
      std::ifstream n(sd + "/name"), d(sd + "/disable"), u(sd + "/usage");
      std::string name;
      int dis = 0;
      long use = 0;
      if (!(n >> name)) break;
      d >> dis;
      u >> use;
      out["cpu" + std::to_string(c)][name] = {dis == 1, use};
    }
  }
  return out;
}

// ---------------------------------------------------------------------------------------------- the node
class Arena : public rclcpp::Node, public Env, public Out {
 public:
  Arena(const Config& cfg, SolverLink& link)
      : rclcpp::Node("x500_arena",
                     rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", !cfg.system_time)})),
        cfg_(cfg),
        link_(link),
        charge_(*cfg.charge_fixed),
        core_(cfg, *this, *this, link, charge_, [this](Job j) { post(std::move(j)); }) {
    L_spans_.init("cbspans", 4, 1000 * 120 + 64, true);  // ~600 callbacks/s at most; 120 s of chunk (go-session0-logging)
    con_q_.reserve(CON_CAP);
    idle0_ = cpuidle();
    idle0_t_ = mono_s();
    const auto q = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().transient_local();  // px4_iface.px4_qos
    sub_odom_ = create_subscription<VehicleOdometry>(
        topic<VehicleOdometry>("/fmu/out/vehicle_odometry"), q,
        wrap<VehicleOdometry>("sub " + topic<VehicleOdometry>("/fmu/out/vehicle_odometry"), [this](const VehicleOdometry& m) {
          OdomIn o;
          o.timestamp = m.timestamp;
          o.timestamp_sample = m.timestamp_sample;
          o.pose_frame = m.pose_frame;
          o.velocity_frame = m.velocity_frame;
          for (int i = 0; i < 3; i++) {
            o.position[i] = m.position[i];
            o.velocity[i] = m.velocity[i];
            o.angular_velocity[i] = m.angular_velocity[i];
          }
          for (int i = 0; i < 4; i++) o.q[i] = m.q[i];
          core_.on_odom(o);
        }));
    sub_status_ = create_subscription<VehicleStatus>(
        topic<VehicleStatus>("/fmu/out/vehicle_status"), q,
        wrap<VehicleStatus>("sub " + topic<VehicleStatus>("/fmu/out/vehicle_status"), [this](const VehicleStatus& m) {
          StatusIn s;
          s.nav_state = m.nav_state;
          s.arming_state = m.arming_state;
          s.failsafe = m.failsafe;
          s.pre_flight_checks_pass = m.pre_flight_checks_pass;
          s.system_id = m.system_id;
          s.component_id = m.component_id;
          s.timestamp = m.timestamp;
          core_.on_status(s);
        }));
    sub_land_ = create_subscription<VehicleLandDetected>(
        topic<VehicleLandDetected>("/fmu/out/vehicle_land_detected"), q,
        wrap<VehicleLandDetected>("sub " + topic<VehicleLandDetected>("/fmu/out/vehicle_land_detected"),
                                  [this](const VehicleLandDetected& m) { core_.on_land(m.landed, m.timestamp); }));
    sub_fs_ = create_subscription<FailsafeFlags>(
        topic<FailsafeFlags>("/fmu/out/failsafe_flags"), q,
        wrap<FailsafeFlags>("sub " + topic<FailsafeFlags>("/fmu/out/failsafe_flags"), [this](const FailsafeFlags& m) {
          core_.on_fs(m.offboard_control_signal_lost, m.local_position_invalid, m.timestamp);
        }));
    sub_mocap_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/x500/mocap_pose", rclcpp::QoS(50),
        wrap<geometry_msgs::msg::PoseStamped>("sub /x500/mocap_pose", [this](const geometry_msgs::msg::PoseStamped& m) {
          core_.on_mocap(m.header.stamp.sec, m.header.stamp.nanosec);
        }));
    if (cfg_.state_est == "n2b")
      sub_lpos_ = create_subscription<VehicleLocalPosition>(
          topic<VehicleLocalPosition>("/fmu/out/vehicle_local_position"), q,
          wrap<VehicleLocalPosition>("sub " + topic<VehicleLocalPosition>("/fmu/out/vehicle_local_position"),
                                     [this](const VehicleLocalPosition& m) {
                                       LposIn l;
                                       l.timestamp = m.timestamp;
                                       l.timestamp_sample = m.timestamp_sample;
                                       l.ax = m.ax;
                                       l.ay = m.ay;
                                       l.az = m.az;
                                       core_.on_lpos(l);
                                     }));
    if (!cfg_.gt_off)
      sub_gt_ = create_subscription<nav_msgs::msg::Odometry>(
          cfg_.gt_topic, rclcpp::SensorDataQoS(),
          wrap<nav_msgs::msg::Odometry>("sub " + cfg_.gt_topic, [this](const nav_msgs::msg::Odometry& m) {
            GtIn g;
            g.stamp = static_cast<double>(m.header.stamp.sec) + static_cast<double>(m.header.stamp.nanosec) * 1e-9;
            g.p[0] = m.pose.pose.position.x;
            g.p[1] = m.pose.pose.position.y;
            g.p[2] = m.pose.pose.position.z;
            g.q[0] = m.pose.pose.orientation.w;
            g.q[1] = m.pose.pose.orientation.x;
            g.q[2] = m.pose.pose.orientation.y;
            g.q[3] = m.pose.pose.orientation.z;
            core_.on_gt(g);
          }));
    pub_ocm_ = create_publisher<OffboardControlMode>(topic<OffboardControlMode>("/fmu/in/offboard_control_mode"), q);
    pub_sp_ = create_publisher<TrajectorySetpoint>(topic<TrajectorySetpoint>("/fmu/in/trajectory_setpoint"), q);
    // go-step4-readiness 3.2: in dry mode the vehicle_command publisher does not exist (structurally no command)
    if (cfg_.dry)
      RCLCPP_WARN(get_logger(), "DRY MODE (step 4): no vehicle_command publisher is created; no arming, no Offboard "
                                "request; setpoints stream at 50 Hz (timestamp 0, a sequence number in yawspeed and, modulo 16, "
                                "in offboard_control_mode flags); "
                                "the supervisor is logged, not enforced; the run ends after %.0f s",
                  cfg_.dry_duration);
    else
      pub_cmd_ = create_publisher<VehicleCommand>(topic<VehicleCommand>("/fmu/in/vehicle_command"), q);
    // the HIL link (connected before the node: the config line and the model check)
    if (cfg_.mode == "sqp") {  // NMPC 2027: the SQP backend in this process (SqpLink); no server, no PSO config
      core_.hil_backend = link_.config_line;
      core_.hil_model = "px4cl_" + cfg_.px4cl_point;
      core_.hil_config = "[]";
      core_.event("SQP: " + link_.config_line + ", model " + core_.hil_model);
    } else {
      std::istringstream is(link_.config_line);
      std::string w;
      std::vector<std::string> tok;
      while (is >> w) tok.push_back(w);
      if (tok.size() < 5 || tok[0] != "config") throw std::runtime_error("no config line from " + cfg_.remote);
      if (!(tok[1] == "10" && tok[2] == "40" && tok[3] == "25" && tok[4] == "25"))
        throw std::runtime_error("server reports " + link_.config_line + ", expected (10, 40, 25, 25)");
      core_.hil_config = "[" + tok[1] + ", " + tok[2] + ", " + tok[3] + ", " + tok[4] + "]";
      for (size_t i = 5; i < tok.size(); i++) {
        if (tok[i].rfind("backend=", 0) == 0) core_.hil_backend = tok[i].substr(8);
        if (tok[i].rfind("model=", 0) == 0) core_.hil_model = tok[i].substr(6);
      }
      core_.event("HIL: solver " + cfg_.remote + ", backend " + core_.hil_backend + ", model " + core_.hil_model +
                  ", config " + core_.hil_config);
      if (!cfg_.remote_model.empty() && core_.hil_model != cfg_.remote_model)
        throw std::runtime_error("HIL: the server reports model=" + core_.hil_model + ", not " + cfg_.remote_model +
                                 ": refusing to run");
    }
    worker_ = std::thread([this] {
      name_this_thread("x500_solver");
      work();
    });
    tick_cb_ = wrap0("timer 50 ms (tick)", [this] { core_.tick(); });
    tick_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(TS), tick_cb_);
    stream_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / STREAM_HZ),
                                         wrap0("timer 20 ms (stream)", [this] { core_.stream(); }));
    try {
      sub_ts_ = create_subscription<TimesyncStatus>(
          topic<TimesyncStatus>("/fmu/out/timesync_status"), q,
          wrap<TimesyncStatus>("sub " + topic<TimesyncStatus>("/fmu/out/timesync_status"), [this](const TimesyncStatus& m) {
            TimesyncIn t;
            t.timestamp = static_cast<double>(m.timestamp);
            t.remote_timestamp = static_cast<double>(m.remote_timestamp);
            t.observed_offset = static_cast<double>(m.observed_offset);
            t.estimated_offset = static_cast<double>(m.estimated_offset);
            t.round_trip_time = static_cast<double>(m.round_trip_time);
            core_.on_timesync(t);
          }));
    } catch (...) {
    }
  }

  ~Arena() override { stop_worker(); }

  // Env
  double now() override {
    if (cfg_.system_time) {
      timespec ts;
      clock_gettime(CLOCK_REALTIME, &ts);
      return static_cast<double>(static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec) * 1e-9;
    }
    return static_cast<double>(get_clock()->now().nanoseconds()) * 1e-9;
  }
  double mono() override { return mono_s(); }
  double thread_cpu() override { return clk(CLOCK_THREAD_CPUTIME_ID); }
  double perf() override { return mono_s(); }
  // (go-session0-fixes 2.4) while the writer runs, console lines are queued here and printed by the writer thread
  // once per flush: an executor callback or the solver thread never blocks on the console (a file on the SD card).
  void info(const std::string& msg) override { console(0, msg); }
  void console(int level, const std::string& msg) {
    {
      std::lock_guard<std::mutex> g(con_m_);
      if (con_on_) {
        if (con_q_.size() >= CON_CAP) {  // bounded (go-session0-logging 3.1): dropped and counted, never blocks
          con_dropped_++;
          return;
        }
        con_q_.emplace_back(level, msg);
        if (con_q_.size() > con_peak_) con_peak_ = con_q_.size();
        return;
      }
    }
    print_line(level, msg);
  }
  void print_line(int level, const std::string& msg) {
    if (level >= 2)
      RCLCPP_ERROR(get_logger(), "%s", msg.c_str());
    else if (level == 1)
      RCLCPP_WARN(get_logger(), "%s", msg.c_str());
    else
      RCLCPP_INFO(get_logger(), "%s", msg.c_str());
  }
  void drain_console() {
    {
      std::lock_guard<std::mutex> g(con_m_);
      con_out_.swap(con_q_);  // both reserved to CON_CAP: the swap never allocates
    }
    for (const auto& l : con_out_) print_line(l.first, l.second);
    con_out_.clear();
  }
  bool solver_dead() const { return solver_dead_.load(); }
  std::string solver_error() {
    std::lock_guard<std::mutex> g(con_m_);
    return solver_err_;
  }
  long rss_kb() override { return ::rss_kb(); }

  // Out
  void setpoint(const SetpointMsg& s) override {
    TrajectorySetpoint m;
    m.timestamp = s.timestamp;
    for (int i = 0; i < 3; i++) {
      m.position[i] = s.position[i];
      m.velocity[i] = s.velocity[i];
      m.acceleration[i] = s.acceleration[i];
      m.jerk[i] = s.jerk[i];
    }
    m.yaw = s.yaw;
    m.yawspeed = s.yawspeed;
    pub_sp_->publish(m);
    n_out_[0].fetch_add(1, std::memory_order_relaxed);
  }
  void offboard_mode(const OcmMsg& o) override {
    OffboardControlMode m;
    m.timestamp = o.timestamp;
    m.position = o.position;
    m.velocity = o.velocity;
    m.acceleration = o.acceleration;
    m.attitude = o.attitude;
    m.body_rate = o.body_rate;
    m.thrust_and_torque = o.thrust_and_torque;
    m.direct_actuator = o.direct_actuator;
    pub_ocm_->publish(m);
    n_out_[1].fetch_add(1, std::memory_order_relaxed);
  }
  void command(const CommandMsg& c) override {
    if (!pub_cmd_) throw std::logic_error("no vehicle_command publisher (dry mode)");
    VehicleCommand m;
    m.timestamp = c.timestamp;
    m.command = c.command;
    m.param1 = c.param1;
    m.param2 = c.param2;
    m.target_system = c.target_system;
    m.target_component = c.target_component;
    m.source_system = c.source_system;
    m.source_component = c.source_component;
    m.from_external = c.from_external;
    pub_cmd_->publish(m);
    n_out_[2].fetch_add(1, std::memory_order_relaxed);
  }

  NodeCore& core() { return core_; }

  void stop_worker() {
    {
      std::lock_guard<std::mutex> g(jm_);
      stop_ = true;
    }
    jcv_.notify_all();
    if (worker_.joinable()) worker_.join();
  }

  // the writer thread: started once the node exists (OUT/raw); the kinds of cbspans are known by then
  void start_writer(const std::string& out, const std::vector<std::string>& argv) {
    mkdir(out.c_str(), 0755);
    mkdir((out + "/raw").c_str(), 0755);
    {  // the arguments, at start (cpp_arena.py needs them when a killed run left no node_summary.json)
      std::ofstream af(out + "/raw/args.json");
      af << "[";
      for (size_t i = 0; i < argv.size(); i++) af << (i ? ", " : "") << Json::esc(argv[i]);
      af << "]\n";
    }
    std::vector<Log*> ls = core_.logs();
    ls.push_back(&L_spans_);
    for (Log* l : link_.logs()) ls.push_back(l);  // NMPC 2027: the SQP log (none for the TCP link)
    writer_ = std::make_unique<LogWriter>(out + "/raw", ls, 1.0, [this](std::string& o) { core_.drain_events(o); });
    writer_->set_console([this] { drain_console(); });
    {
      std::lock_guard<std::mutex> g(con_m_);
      con_on_ = true;
    }
    // go-step4-readiness 3.3: per flush (1 s) the cumulative message counts per input kind and per output
    std::string hdr = "t_mono";
    for (const auto& k : kinds_) hdr += "," + k;
    hdr += ",out trajectory_setpoint,out offboard_control_mode,out vehicle_command";
    writer_->set_counts(hdr, [this](std::string& row) {
      for (size_t i = 0; i < kinds_.size(); i++) row += "," + std::to_string(n_in_[i].load(std::memory_order_relaxed));
      for (auto& c : n_out_) row += "," + std::to_string(c.load(std::memory_order_relaxed));
    });
    std::ofstream kf(out + "/raw/cbspans_kinds.txt");
    for (const auto& k : kinds_) kf << k << "\n";
    writer_->start();
  }

  void write(const std::string& out, const std::vector<std::string>& argv, double t_wall0, const std::string& error) {
    if (writer_) writer_->stop();  // the last flush (and the console lines queued until then)
    {
      std::lock_guard<std::mutex> g(con_m_);
      con_on_ = false;
    }
    drain_console();
    // extras: args, RSS at the end, cpuidle (as arena_node's diag_config), threads
    std::ostringstream e;
    e << ",\n \"args\": [";
    for (size_t i = 0; i < argv.size(); i++) e << (i ? ", " : "") << Json::esc(argv[i]);
    e << "],\n \"rss_end\": {\"rss_kb\": " << ::rss_kb() << ", \"t_sim\": " << Json::num(now())
      << ", \"gc_freeze_count\": 0},\n";
    const auto idle1 = cpuidle();
    e << " \"cpuidle_disabled\": {";
    size_t i = 0;
    for (const auto& c : idle1) {
      e << (i++ ? ", " : "") << Json::esc(c.first) << ": {";
      size_t j = 0;
      for (const auto& s : c.second) e << (j++ ? ", " : "") << Json::esc(s.first) << ": " << (s.second.first ? "true" : "false");
      e << "}";
    }
    e << "},\n \"cpuidle_usage_delta\": ";
    if (idle0_.empty() || idle1.empty()) {
      e << "null";
    } else {
      std::map<std::string, long> tot;
      std::ostringstream per;
      i = 0;
      for (const auto& c : idle1) {
        if (!idle0_.count(c.first)) continue;
        per << (i++ ? ", " : "") << Json::esc(c.first) << ": {";
        size_t j = 0;
        for (const auto& s : c.second) {
          const auto it = idle0_.at(c.first).find(s.first);
          const long d = s.second.second - (it == idle0_.at(c.first).end() ? 0 : it->second.second);
          tot[s.first] += d;
          per << (j++ ? ", " : "") << Json::esc(s.first) << ": " << d;
        }
        per << "}";
      }
      long n = 0;
      for (const auto& t : tot) n += t.second;
      if (!n) n = 1;
      const double dt = std::max(mono_s() - idle0_t_, 1e-9);
      e << "{\"per_cpu\": {" << per.str() << "}, \"total\": {";
      i = 0;
      for (const auto& t : tot) e << (i++ ? ", " : "") << Json::esc(t.first) << ": " << t.second;
      e << "}, \"share\": {";
      i = 0;
      for (const auto& t : tot) e << (i++ ? ", " : "") << Json::esc(t.first) << ": " << Json::num(double(t.second) / n);
      e << "}, \"per_s\": {";
      i = 0;
      for (const auto& t : tot) e << (i++ ? ", " : "") << Json::esc(t.first) << ": " << Json::num(t.second / dt);
      e << "}, \"seconds\": " << Json::num(dt) << "}";
    }
    e << ",\n \"threads\": \"executor (single-threaded: subscriptions, tick, stream; this process's main thread "
         "x500_node) + x500_solver + x500_writer; rclcpp's clock thread for /clock (per-thread CPU: raw/threads.csv)\", "
         "\"t_wall0\": "
      << Json::num(t_wall0) << ", \"link_timeouts\": " << link_.timeouts << ",\n \"writer\": {\"interval_s\": 1.0, "
      << "\"flushes\": " << (writer_ ? writer_->flushes() : 0) << ", \"max_flush_ms\": "
      << Json::num(writer_ ? writer_->max_flush_ms() : 0.0) << ", \"thread_cpu_s\": "
      << Json::num(writer_ ? writer_->cpu_s() : 0.0) << ", \"cbspans_rows\": " << L_spans_.total_rows()
      << ", \"cbspans_dropped\": " << L_spans_.dropped_rows() << ", \"cbspans_chunk_rows\": "
      << L_spans_.capacity_values() / 4 << ", \"cbspans_hwm_rows\": " << L_spans_.hwm_rows()
      << ", \"console_queue_cap\": " << CON_CAP << ", \"console_queue_peak\": " << con_peak_
      << ", \"console_lines_dropped\": " << con_dropped_ << ", " << (writer_ ? writer_->stats_json() : std::string("\"write_errors\": null"))
      << "},\n \"memory\": {\"rss_kb_after_prefault\": " << rss_prefault_kb << ", \"rss_kb_end\": " << ::rss_kb()
      << ", \"memavailable_kb_start\": " << memavail_start_kb << ", \"memavailable_kb_end\": " << meminfo_kb("MemAvailable")
      << ", \"vmswap_kb_end\": " << status_kb("VmSwap") << "},\n \"error\": "
      << (error.empty() ? std::string("null") : Json::esc(error));
    std::ofstream(out + "/node_summary.json") << core_.summary_json(e.str());
  }

 private:
  // each callback: the stall mark, its wall span and thread CPU time (cbspans)
  template <class M, class F>
  std::function<void(const typename M::SharedPtr)> wrap(const std::string& kind, F f) {
    const double kid = static_cast<double>(kinds_.size());
    kinds_.push_back(kind);
    return [this, kid, f](const typename M::SharedPtr m) {
      const double t0 = mono_s(), c0 = clk(CLOCK_THREAD_CPUTIME_ID);
      core_.callback_mark();
      n_in_[static_cast<size_t>(kid)].fetch_add(1, std::memory_order_relaxed);
      f(*m);
      L_spans_.add({t0, mono_s(), kid, clk(CLOCK_THREAD_CPUTIME_ID) - c0});
    };
  }
  template <class F>
  std::function<void()> wrap0(const std::string& kind, F f) {
    const double kid = static_cast<double>(kinds_.size());
    kinds_.push_back(kind);
    return [this, kid, f]() {
      const double t0 = mono_s(), c0 = clk(CLOCK_THREAD_CPUTIME_ID);
      core_.callback_mark();
      n_in_[static_cast<size_t>(kid)].fetch_add(1, std::memory_order_relaxed);
      f();
      L_spans_.add({t0, mono_s(), kid, clk(CLOCK_THREAD_CPUTIME_ID) - c0});
    };
  }

  void post(Job j) {
    {
      std::lock_guard<std::mutex> g(jm_);
      jobs_.push_back(std::move(j));
    }
    jcv_.notify_one();
  }

  void work() {
    for (;;) {
      Job job;
      {
        std::unique_lock<std::mutex> g(jm_);
        jcv_.wait(g, [this] { return stop_ || !jobs_.empty(); });
        if (stop_ && jobs_.empty()) return;
        job = std::move(jobs_.front());
        jobs_.pop_front();
      }
      const double w0 = mono_s(), s0 = now();
      double m_reply = NAN;
      Reply rep;
      try {
        rep = link_.receive(m_reply);
      } catch (const std::exception& e) {  // (Python: the worker thread dies with the exception)
        {
          std::lock_guard<std::mutex> g(con_m_);
          solver_err_ = e.what();
        }
        solver_dead_.store(true);  // the executor thread hands it to the core (go-session0-fixes 2.2)
        console(2, std::string("solver thread: ") + e.what());
        return;
      }
      core_.complete(job, rep, w0, s0, m_reply, rep.ok ? m_reply - link_.t0() : NAN);
      link_.after_reply(job.k);  // NMPC 2027: the SQP diagnostics, after the plan is stored (TCP: nothing)
    }
  }

  Config cfg_;
  SolverLink& link_;
  FixedCharge charge_;
  NodeCore core_;
  Log L_spans_;
  std::vector<std::string> kinds_;
  std::array<std::atomic<uint64_t>, 32> n_in_{};   // per callback kind (go-step4-readiness 3.3: rates per second)
  std::array<std::atomic<uint64_t>, 3> n_out_{};   // trajectory_setpoint, offboard_control_mode, vehicle_command
  std::unique_ptr<LogWriter> writer_;
  std::map<std::string, std::map<std::string, std::pair<bool, long>>> idle0_;
  double idle0_t_ = 0;
  rclcpp::Subscription<VehicleOdometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<VehicleLandDetected>::SharedPtr sub_land_;
  rclcpp::Subscription<FailsafeFlags>::SharedPtr sub_fs_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_mocap_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr sub_lpos_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_gt_;
  rclcpp::Subscription<TimesyncStatus>::SharedPtr sub_ts_;
  rclcpp::Publisher<OffboardControlMode>::SharedPtr pub_ocm_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr pub_sp_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr pub_cmd_;
  rclcpp::TimerBase::SharedPtr tick_timer_, stream_timer_;
  std::function<void()> tick_cb_;  // the tick timer's wrapped callback (counted in counts.csv and cbspans)

 public:
  // TEST ONLY (env X500_TEST_TICK_EXTRA="BEFORE,AFTER"): BEFORE tick-timer firings before the first spin (the race of
  // session 0's run B: a tick before the first stream call) and AFTER firings once the core is done, each through the
  // timer's own wrapped callback, on the executor thread. go session0-tickcount 3.
  void test_tick_fire(int n) {
    for (int i = 0; i < n; i++) tick_cb_();
  }

 private:
  std::thread worker_;
  std::mutex jm_;
  std::condition_variable jcv_;
  std::deque<Job> jobs_;
  bool stop_ = false;
  std::mutex con_m_;
  bool con_on_ = false;
  static constexpr size_t CON_CAP = 4096;  // console lines held between two flushes (a stalled writer: up to this)
  std::vector<std::pair<int, std::string>> con_q_, con_out_;
  size_t con_peak_ = 0, con_dropped_ = 0;
 public:
  long rss_prefault_kb = -1, memavail_start_kb = -1;
 private:
  std::atomic<bool> solver_dead_{false};
  std::string solver_err_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  const auto nonros = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<std::string> args, all(nonros.begin() + 1, nonros.end());
  std::string points_dir = X500_POINTS_DIR;
  for (size_t i = 0; i < all.size(); i++) {
    if (all[i] == "--points-dir" && i + 1 < all.size()) {
      points_dir = all[++i];
      continue;
    }
    args.push_back(all[i]);
  }
  Config cfg;
  try {
    cfg = parse_args(args);
    cfg.point = load_point(points_dir + "/" + cfg.px4cl_point + ".json");
    if (cfg.out.empty()) throw std::invalid_argument("--out is required");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "x500_node: %s\n", e.what());
    rclcpp::shutdown();
    return 2;
  }
  cfg.chunked_logs = true;
  name_this_thread("x500_node");
  int rc = 2;
  std::unique_ptr<SolverLink> link;
  std::shared_ptr<Arena> node;
  double t_wall0 = mono_s();
  try {
    const long memavail0 = meminfo_kb("MemAvailable");
    if (cfg.mode == "sqp") {
#if X500_SQP
      link = std::make_unique<SqpLink>(cfg.sqp_variant, cfg.sqp_conv, cfg.sqp_weights, true);
#else
      throw std::invalid_argument("--mode sqp: this x500_node was built without -DX500_SQP=ON");
#endif
    } else {
      link = std::make_unique<TcpLink>(cfg.remote, cfg.remote_deadline);
    }
    node = std::make_shared<Arena>(cfg, *link);  // the bounded logs are reserved and pre-faulted here
    node->start_writer(cfg.out, args);              // ... and the writer's spare buffers here, before any spin
    node->memavail_start_kb = memavail0;
    node->rss_prefault_kb = rss_kb();
    rclcpp::executors::SingleThreadedExecutor ex;
    ex.add_node(node);
    t_wall0 = mono_s();
    node->core().set_wall0(t_wall0);
    int test_before = 0, test_after = 0;
    if (const char* e = std::getenv("X500_TEST_TICK_EXTRA")) std::sscanf(e, "%d,%d", &test_before, &test_after);
    node->test_tick_fire(test_before);
    bool solver_reported = false;
    while (rclcpp::ok() && !node->core().done() && mono_s() - t_wall0 < cfg.wall_limit) {
      ex.spin_once(std::chrono::milliseconds(10));
      if (!solver_reported && node->solver_dead()) {  // on the executor thread, as every other core call
        solver_reported = true;
        node->core().solver_died(node->solver_error());
      }
    }
    if (node->core().done()) node->test_tick_fire(test_after);
    if (!node->core().done())
      node->core().finish("incomplete", rclcpp::ok() ? "wall-time limit " + py_repr(cfg.wall_limit) + " s"
                                                     : std::string("stopped by a signal (SIGINT/SIGTERM)"));
    node->stop_worker();
    node->write(cfg.out, args, t_wall0, "");
    const std::string s = node->core().summary_json("");
    rc = s.find("\"outcome\": \"complete\"") != std::string::npos ? 0 : 2;
    ex.remove_node(node);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "x500_node: %s\n", e.what());
    rc = 1;
    if (node) {  // the crash path: what was logged so far, and the exception in node_summary.json
      try {
        node->core().finish("incomplete", std::string("node exception: ") + e.what());
        node->stop_worker();
        node->write(cfg.out, args, t_wall0, e.what());
      } catch (const std::exception& e2) {
        std::fprintf(stderr, "x500_node: writing the logs after the exception failed: %s\n", e2.what());
      }
    }
  }
  rclcpp::shutdown();
  return rc;
}

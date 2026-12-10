#include "x500/logbuf.hpp"

#include <dirent.h>
#include <pthread.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <sstream>

#include "x500/vehicle.hpp"

namespace x500 {

bool write_npy_rows(const std::string& path, const std::vector<double>& data, int cols) {
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  const size_t n = cols ? data.size() / cols : 0;
  std::string shape = n == 0 ? "(0,)" : "(" + std::to_string(n) + ", " + std::to_string(cols) + ")";
  std::string hdr = "{'descr': '<f8', 'fortran_order': False, 'shape': " + shape + ", }";
  const size_t base = 10;  // magic(6) + version(2) + header length(2)
  size_t total = base + hdr.size() + 1;
  const size_t pad = (64 - total % 64) % 64;
  hdr += std::string(pad, ' ');
  hdr += '\n';
  const unsigned short hl = static_cast<unsigned short>(hdr.size());
  const unsigned char magic[8] = {0x93, 'N', 'U', 'M', 'P', 'Y', 1, 0};
  std::fwrite(magic, 1, 8, f);
  const unsigned char hlb[2] = {static_cast<unsigned char>(hl & 0xff), static_cast<unsigned char>(hl >> 8)};
  std::fwrite(hlb, 1, 2, f);
  std::fwrite(hdr.data(), 1, hdr.size(), f);
  if (n) std::fwrite(data.data(), sizeof(double), n * cols, f);
  return std::fclose(f) == 0;
}

bool write_npy(const std::string& path, const Log& log) { return write_npy_rows(path, log.data(), log.cols); }

void name_this_thread(const char* name) { pthread_setname_np(pthread_self(), name); }

static double mono_s() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

FILE* LogWriter::open_(const std::string& name) {
  fstat_.push_back(FileStat{name});
  FILE* f = std::fopen((dir_ + "/" + name).c_str(), "wb");
  if (!f) {
    fstat_.back().fails++;
    fstat_.back().last_errno = errno;
  }
  return f;
}

void LogWriter::put_(size_t fi, FILE* f, const void* p, size_t size, size_t n) {
  if (!f || n == 0) return;
  FileStat& s = fstat_[fi];
  size_t want = n;
  if (!fault_kind_.empty() && !fault_done_ && fi < logs_.size() && flushes_.load() >= fault_flush_) {  // (test hook)
    fault_done_ = true;  // once, on the first non-empty log write at or after flush N
    if (fault_kind_ == "error") {
      s.fails++;
      s.last_errno = EIO;
      return;
    }
    want = n / 2;  // "short": half of the values written, as a short write
  }
  errno = 0;
  const size_t w = std::fwrite(p, size, want, f);
  if (w != n) {
    s.short_writes++;
    s.last_errno = errno ? errno : EIO;
  }
}

void LogWriter::sync_(size_t fi, FILE* f) {
  if (!f) return;
  FileStat& s = fstat_[fi];
  const double t = mono_s();
  if (std::fflush(f) != 0) {
    s.fails++;
    s.last_errno = errno;
  }
  if (fdatasync(fileno(f)) != 0) {
    s.fails++;
    s.last_errno = errno;
  }
  const double ms = 1e3 * (mono_s() - t);
  if (ms > st_sync_) {
    st_sync_ = ms;
    st_sync_file_ = s.name;
  }
}

long LogWriter::write_errors() const {
  long n = 0;
  for (const auto& s : fstat_) n += s.fails + s.short_writes;
  return n;
}

std::string LogWriter::stats_json() const {
  std::ostringstream o;
  o << "\"write_errors\": " << write_errors() << ", \"files_with_errors\": {";
  size_t i = 0;
  for (const auto& s : fstat_)
    if (s.fails || s.short_writes)
      o << (i++ ? ", " : "") << Json::esc(s.name) << ": {\"failed_calls\": " << s.fails << ", \"short_writes\": "
        << s.short_writes << ", \"last_errno\": " << s.last_errno << ", \"error\": " << Json::esc(std::strerror(s.last_errno))
        << "}";
  o << "}, \"step_max_ms\": {\"console\": " << Json::num(st_console_) << ", \"logs_swap_write\": "
    << Json::num(st_logs_) << ", \"events\": " << Json::num(st_events_) << ", \"proc_reads\": " << Json::num(st_proc_)
    << ", \"counts\": " << Json::num(st_counts_) << ", \"fflush_fdatasync_one_file\": " << Json::num(st_sync_)
    << ", \"fflush_fdatasync_file\": " << Json::esc(st_sync_file_) << "}";
  return o.str();
}

LogWriter::LogWriter(std::string dir, std::vector<Log*> logs, double interval_s, std::function<void(std::string&)> ev)
    : dir_(std::move(dir)), logs_(std::move(logs)), interval_s_(interval_s), events_(std::move(ev)) {
  t_start_ = mono_s();
  if (const char* e = std::getenv("X500_TEST_WRITER_STALL")) std::sscanf(e, "%lf,%lf", &stall_at_, &stall_s_);
  if (const char* e = std::getenv("X500_TEST_WRITER_FAULT")) {
    const std::string v(e);
    const auto c = v.find(':');
    if (c != std::string::npos) {
      fault_kind_ = v.substr(0, c);
      fault_flush_ = std::atol(v.c_str() + c + 1);
    }
  }
  mkdir(dir_.c_str(), 0755);
  std::ostringstream js;
  js << "{\"format\": \"float64 little-endian rows, C order; <name>.f64 per log\", \"interval_s\": "
     << Json::num(interval_s_) << ", \"logs\": {";
  for (size_t i = 0; i < logs_.size(); i++) {
    Log* l = logs_[i];
    js << (i ? ", " : "") << Json::esc(l->name) << ": {\"cols\": " << l->cols << ", \"chunk_rows\": "
       << (l->cols ? l->capacity_values() / l->cols : 0) << "}";
    spare_.emplace_back();
    spare_.back().reserve(l->capacity_values());
    if (l->bounded()) Log::prefault(spare_.back(), l->capacity_values());
    files_.push_back(open_(l->name + ".f64"));
  }
  js << "}}\n";
  std::ofstream(dir_ + "/logs.json") << js.str();
  fi_ev_ = fstat_.size();
  ev_ = open_("events.jsonl");
  fi_th_ = fstat_.size();
  th_ = open_("threads.csv");
  if (th_) std::fprintf(th_, "t_mono,tid,name,utime_ticks,stime_ticks,clk_tck,minflt,majflt\n");
}

void LogWriter::set_counts(const std::string& header, std::function<void(std::string&)> row) {
  std::lock_guard<std::mutex> fg(flush_m_);
  fi_cn_ = fstat_.size();
  cn_ = open_("counts.csv");
  if (cn_) std::fprintf(cn_, "%s\n", header.c_str());
  counts_ = std::move(row);
}

LogWriter::~LogWriter() {
  stop();
  for (FILE* f : files_)
    if (f) std::fclose(f);
  if (ev_) std::fclose(ev_);
  if (cn_) std::fclose(cn_);
  if (th_) std::fclose(th_);
}

void LogWriter::start() {
  started_ = true;
  thread_ = std::thread([this] { run(); });
}

void LogWriter::stop() {
  {
    std::lock_guard<std::mutex> g(m_);
    if (stop_) return;
    stop_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  flush();  // what came after the thread's last pass
}

void LogWriter::run() {
  name_this_thread("x500_writer");
  std::unique_lock<std::mutex> g(m_);
  while (!stop_) {
    cv_.wait_for(g, std::chrono::duration<double>(interval_s_), [this] { return stop_; });
    if (stop_) break;
    g.unlock();
    flush();
    timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    cpu_s_.store(static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9);
    g.lock();
  }
}

void LogWriter::flush() {
  std::lock_guard<std::mutex> fg(flush_m_);
  const double t0 = mono_s();
  if (stall_at_ >= 0 && !stalled_ && t0 - t_start_ >= stall_at_) {  // (test hook) a writer stuck inside a flush
    stalled_ = true;
    std::this_thread::sleep_for(std::chrono::duration<double>(stall_s_));
  }
  double t = mono_s();
  auto step = [&t](double& mx) {
    const double now = mono_s(), ms = 1e3 * (now - t);
    if (ms > mx) mx = ms;
    t = now;
  };
  if (console_) console_();  // the node's console lines (go-session0-fixes 2.4), before the files
  step(st_console_);
  for (size_t i = 0; i < logs_.size(); i++) {
    std::vector<double>& s = spare_[i];
    s.clear();
    logs_[i]->take(s);  // s now holds the unwritten rows; the log continues in s's old (empty) buffer
    put_(i, files_[i], s.data(), sizeof(double), s.size());
    s.clear();
  }
  step(st_logs_);
  if (events_ && ev_) {
    std::string lines;
    events_(lines);
    put_(fi_ev_, ev_, lines.data(), 1, lines.size());
  }
  step(st_events_);
  if (th_) {  // every thread's CPU time (utime, stime in clock ticks) and page faults, from /proc/self/task/*/stat
    const long tck = sysconf(_SC_CLK_TCK);
    if (DIR* d = opendir("/proc/self/task")) {
      std::string rows;
      while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::ifstream f(std::string("/proc/self/task/") + e->d_name + "/stat");
        std::string st;
        std::getline(f, st);
        const auto a = st.find('('), b = st.rfind(')');
        if (a == std::string::npos || b == std::string::npos) continue;
        std::istringstream rest(st.substr(b + 2));
        std::string tok;
        long ut = 0, stt = 0, minflt = 0, majflt = 0;
        for (int k = 3; k <= 15 && rest >> tok; k++) {  // fields 10, 12: minflt, majflt; 14, 15: utime, stime
          if (k == 10) minflt = std::atol(tok.c_str());
          if (k == 12) majflt = std::atol(tok.c_str());
          if (k == 14) ut = std::atol(tok.c_str());
          if (k == 15) stt = std::atol(tok.c_str());
        }
        char line[256];
        std::snprintf(line, sizeof line, "%.6f,%s,%s,%ld,%ld,%ld,%ld,%ld\n", t0, e->d_name,
                      st.substr(a + 1, b - a - 1).c_str(), ut, stt, tck, minflt, majflt);
        rows += line;
      }
      closedir(d);
      step(st_proc_);
      put_(fi_th_, th_, rows.data(), 1, rows.size());
    }
  }
  for (size_t i = 0; i < files_.size(); i++) sync_(i, files_[i]);
  t = mono_s();
  if (cn_ && counts_) {
    std::string row;
    char b[32];
    std::snprintf(b, sizeof b, "%.6f", t0);
    row = b;
    counts_(row);
    row += "\n";
    put_(fi_cn_, cn_, row.data(), 1, row.size());
  }
  step(st_counts_);
  sync_(fi_ev_, ev_);
  sync_(fi_th_, th_);
  sync_(fi_cn_, cn_);
  flushes_++;
  const double ms = 1e3 * (mono_s() - t0);
  if (ms > max_flush_ms_.load()) max_flush_ms_.store(ms);
}

}  // namespace x500

namespace x500 {

std::string Json::esc(const std::string& v) {
  std::string o = "\"";
  for (unsigned char c : v) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\t': o += "\\t"; break;
      case '\r': o += "\\r"; break;
      default:
        if (c < 0x20) {
          char b[8];
          std::snprintf(b, sizeof b, "\\u%04x", c);
          o += b;
        } else {
          o += static_cast<char>(c);
        }
    }
  }
  return o + "\"";
}

std::string Json::num(double v) {
  if (std::isnan(v)) return "NaN";
  if (std::isinf(v)) return v > 0 ? "Infinity" : "-Infinity";
  return py_repr(v);
}

}  // namespace x500

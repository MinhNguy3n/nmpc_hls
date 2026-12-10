#include "x500/logbuf.hpp"

#include <dirent.h>
#include <pthread.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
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

LogWriter::LogWriter(std::string dir, std::vector<Log*> logs, double interval_s, std::function<void(std::string&)> ev)
    : dir_(std::move(dir)), logs_(std::move(logs)), interval_s_(interval_s), events_(std::move(ev)) {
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
    files_.push_back(std::fopen((dir_ + "/" + l->name + ".f64").c_str(), "wb"));
  }
  js << "}}\n";
  std::ofstream(dir_ + "/logs.json") << js.str();
  ev_ = std::fopen((dir_ + "/events.jsonl").c_str(), "wb");
  th_ = std::fopen((dir_ + "/threads.csv").c_str(), "wb");
  if (th_) std::fprintf(th_, "t_mono,tid,name,utime_ticks,stime_ticks,clk_tck\n");
}

void LogWriter::set_counts(const std::string& header, std::function<void(std::string&)> row) {
  std::lock_guard<std::mutex> fg(flush_m_);
  cn_ = std::fopen((dir_ + "/counts.csv").c_str(), "wb");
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

static double mono_s() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

void LogWriter::flush() {
  std::lock_guard<std::mutex> fg(flush_m_);
  const double t0 = mono_s();
  for (size_t i = 0; i < logs_.size(); i++) {
    std::vector<double>& s = spare_[i];
    s.clear();
    logs_[i]->take(s);  // s now holds the unwritten rows; the log continues in s's old (empty) buffer
    if (files_[i] && !s.empty()) std::fwrite(s.data(), sizeof(double), s.size(), files_[i]);
    s.clear();
  }
  if (events_ && ev_) {
    std::string lines;
    events_(lines);
    if (!lines.empty()) std::fwrite(lines.data(), 1, lines.size(), ev_);
  }
  if (th_) {  // every thread's CPU time (utime, stime in clock ticks), from /proc/self/task/*/stat
    const long tck = sysconf(_SC_CLK_TCK);
    if (DIR* d = opendir("/proc/self/task")) {
      while (dirent* e = readdir(d)) {
        if (e->d_name[0] == '.') continue;
        std::ifstream f(std::string("/proc/self/task/") + e->d_name + "/stat");
        std::string st;
        std::getline(f, st);
        const auto a = st.find('('), b = st.rfind(')');
        if (a == std::string::npos || b == std::string::npos) continue;
        std::istringstream rest(st.substr(b + 2));
        std::string tok;
        long ut = 0, stt = 0;
        for (int k = 3; k <= 15 && rest >> tok; k++) {  // fields 14, 15: utime, stime
          if (k == 14) ut = std::atol(tok.c_str());
          if (k == 15) stt = std::atol(tok.c_str());
        }
        std::fprintf(th_, "%.6f,%s,%s,%ld,%ld,%ld\n", t0, e->d_name, st.substr(a + 1, b - a - 1).c_str(), ut, stt,
                     tck);
      }
      closedir(d);
    }
  }
  for (FILE* f : files_)
    if (f) {
      std::fflush(f);
      fdatasync(fileno(f));
    }
  if (cn_ && counts_) {
    std::string row;
    char b[32];
    std::snprintf(b, sizeof b, "%.6f", t0);
    row = b;
    counts_(row);
    std::fprintf(cn_, "%s\n", row.c_str());
  }
  for (FILE* f : {ev_, th_, cn_})
    if (f) {
      std::fflush(f);
      fdatasync(fileno(f));
    }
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

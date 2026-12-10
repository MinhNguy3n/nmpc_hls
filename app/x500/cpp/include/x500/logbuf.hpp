// Column logs (float64 rows) and their writer (docs/x500/cpp_node_plan.md section 2.5).
//  - Log: the rows not yet written (the active chunk), behind a short per-log lock. In the node a log is BOUNDED:
//    its chunk's memory is reserved once (rows for the chunk interval x a margin) and an add never reallocates; an add
//    that would exceed it is dropped and counted (dropped_rows; reported). In the harness a log is unbounded (all rows
//    in memory, written at the end as .npy, as before).
//  - LogWriter: a thread off the executor; every interval it swaps each log's chunk with an empty spare (a pointer
//    swap under the log's lock), appends the rows to raw/<log>.f64 (float64, C order; the columns in raw/logs.json),
//    appends the new events to raw/events.jsonl, samples the threads' CPU time into raw/threads.csv, then fdatasync()s.
//    A kill or a power cut loses at most one interval; cpp_arena.py loads the chunk files into the usual layout.
#pragma once

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace x500 {

class Log {
 public:
  std::string name;
  int cols = 0;

  Log() = default;
  Log(const Log&) = delete;
  Log& operator=(const Log&) = delete;
  // unbounded: reserve a first guess, grow as needed (harness); bounded: exactly cap_rows rows, never more (node)
  void init(std::string n, int c, size_t rows, bool bounded = false) {
    name = std::move(n);
    cols = c;
    bounded_ = bounded;
    cap_ = rows * static_cast<size_t>(c);
    data_.clear();
    data_.reserve(cap_);
    if (bounded) prefault(data_, cap_);
  }
  // (go-session0-logging 3.1) touch every page of a reserved buffer once with valid writes, so that no callback takes
  // a first-touch page fault during the run (reserve() alone maps nothing)
  static void prefault(std::vector<double>& v, size_t n) {
    v.assign(n, 0.0);
    v.clear();  // the capacity (and the touched pages) stay
  }
  void add(std::initializer_list<double> v) { add(v.begin(), static_cast<int>(v.size())); }
  void add(const double* v, int n) {
    std::lock_guard<std::mutex> g(m_);
    if (bounded_ && data_.size() + static_cast<size_t>(n) > cap_) {
      dropped_rows_++;
      return;
    }
    data_.insert(data_.end(), v, v + n);
    total_rows_++;
  }
  // the writer: the unwritten rows into out (empty, its capacity reserved), out's empty buffer becomes the chunk
  void take(std::vector<double>& out) {
    std::lock_guard<std::mutex> g(m_);
    const size_t held = cols ? data_.size() / static_cast<size_t>(cols) : 0;
    if (held > hwm_rows_) hwm_rows_ = held;  // the most rows a chunk held when the writer took it
    std::swap(data_, out);
  }
  size_t hwm_rows() const {
    std::lock_guard<std::mutex> g(m_);
    return hwm_rows_;
  }
  size_t capacity_values() const { return cap_; }
  bool bounded() const { return bounded_; }
  size_t total_rows() const {
    std::lock_guard<std::mutex> g(m_);
    return total_rows_;
  }
  size_t dropped_rows() const {
    std::lock_guard<std::mutex> g(m_);
    return dropped_rows_;
  }
  // unbounded logs only (harness, end of run): the rows held
  size_t rows() const { return cols ? data_.size() / cols : 0; }
  const double* row(size_t i) const { return data_.data() + i * cols; }
  const std::vector<double>& data() const { return data_; }

 private:
  mutable std::mutex m_;
  std::vector<double> data_;
  size_t cap_ = 0, total_rows_ = 0, dropped_rows_ = 0, hwm_rows_ = 0;
  bool bounded_ = false;
};

// numpy .npy (version 1.0, '<f8', C order) of an unbounded log's rows; shape (rows, cols), or (0,) when empty
bool write_npy(const std::string& path, const Log& log);
bool write_npy_rows(const std::string& path, const std::vector<double>& data, int cols);

class LogWriter {
 public:
  // events: appends the events not yet written, one JSON object per line, to the string it is given
  LogWriter(std::string dir, std::vector<Log*> logs, double interval_s,
            std::function<void(std::string&)> events = nullptr);
  ~LogWriter();
  void start();
  void stop();  // a last flush, then the thread ends
  void flush();  // one flush (also called by the thread)
  double cpu_s() const { return cpu_s_.load(); }  // the writer thread's own CPU time
  long flushes() const { return flushes_.load(); }
  double max_flush_ms() const { return max_flush_ms_.load(); }
  // raw/counts.csv: the header once, then one row per flush (t_mono, then what row() appends)
  void set_counts(const std::string& header, std::function<void(std::string&)> row);
  // (go-session0-fixes 2.4) called first in every flush, on the writer thread: the node's console lines leave the
  // executor callbacks and the solver thread this way (no blocking console or file write on a real-time path)
  void set_console(std::function<void()> drain) { console_ = std::move(drain); }
  // (go-session0-logging 3.1) every file call checked: per file the failed calls, the short writes and the last
  // errno; and the time of each step of a flush (maxima). As JSON for node_summary.json's "writer"; after stop().
  std::string stats_json() const;
  long write_errors() const;  // failed calls + short writes, over all files

 private:
  struct FileStat {
    std::string name;
    long fails = 0, short_writes = 0;
    int last_errno = 0;
  };
  FILE* open_(const std::string& name);
  void put_(size_t fi, FILE* f, const void* p, size_t size, size_t n);  // fwrite, checked (and the test faults)
  void sync_(size_t fi, FILE* f);                                          // fflush + fdatasync, checked and timed
  std::vector<FileStat> fstat_;  // per file: the logs (same order), then events, threads, counts
  size_t fi_ev_ = 0, fi_th_ = 0, fi_cn_ = 0;
  double st_console_ = 0, st_logs_ = 0, st_events_ = 0, st_proc_ = 0, st_counts_ = 0, st_sync_ = 0;
  std::string st_sync_file_;
  // test hooks (environment, read once): X500_TEST_WRITER_STALL="START_S,DURATION_S" (one sleep inside the first
  // flush after START_S); X500_TEST_WRITER_FAULT="short:N" or "error:N" (flush N, the first log file)
  double stall_at_ = -1, stall_s_ = 0, t_start_ = 0;
  bool stalled_ = false;
  std::string fault_kind_;
  long fault_flush_ = -1;
  bool fault_done_ = false;
  void run();
  std::string dir_;
  std::vector<Log*> logs_;
  std::vector<std::vector<double>> spare_;
  std::vector<FILE*> files_;
  FILE* ev_ = nullptr;
  FILE* th_ = nullptr;
  FILE* cn_ = nullptr;
  std::function<void(std::string&)> counts_;
  std::function<void()> console_;
  double interval_s_;
  std::function<void(std::string&)> events_;
  std::thread thread_;
  std::mutex m_, flush_m_;
  std::condition_variable cv_;
  bool stop_ = false, started_ = false;
  std::atomic<double> cpu_s_{0.0}, max_flush_ms_{0.0};
  std::atomic<long> flushes_{0};
};

// JSON
struct Json {
  std::string s;
  static std::string esc(const std::string& v);
  static std::string num(double v);  // Python json.dumps of a float (repr; NaN/Infinity as Python writes them)
};

// a thread's name (shown in /proc and raw/threads.csv)
void name_this_thread(const char* name);

}  // namespace x500

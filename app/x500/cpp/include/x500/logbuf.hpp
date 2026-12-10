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
    std::swap(data_, out);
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
  size_t cap_ = 0, total_rows_ = 0, dropped_rows_ = 0;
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

 private:
  void run();
  std::string dir_;
  std::vector<Log*> logs_;
  std::vector<std::vector<double>> spare_;
  std::vector<FILE*> files_;
  FILE* ev_ = nullptr;
  FILE* th_ = nullptr;
  FILE* cn_ = nullptr;
  std::function<void(std::string&)> counts_;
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

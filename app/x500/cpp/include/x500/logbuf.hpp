// Column logs (float64 rows), reserved at start so that an append does not reach the allocator in steady state;
// written only when the node stops (.npy, float64, C order). And a minimal JSON writer for the summary.
#pragma once

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <map>
#include <string>
#include <vector>

namespace x500 {

struct Log {
  std::string name;
  int cols = 0;
  std::vector<double> data;
  Log() = default;
  Log(std::string n, int c, size_t reserve_rows) : name(std::move(n)), cols(c) { data.reserve(reserve_rows * c); }
  size_t rows() const { return cols ? data.size() / cols : 0; }
  void add(std::initializer_list<double> v) { data.insert(data.end(), v.begin(), v.end()); }
  void add(const double* v, int n) { data.insert(data.end(), v, v + n); }
  const double* row(size_t i) const { return data.data() + i * cols; }
};

// numpy .npy (version 1.0, '<f8', C order); shape (rows, cols), or (0,) for an empty log (as np.array([], float))
bool write_npy(const std::string& path, const Log& log);

// JSON
struct Json {
  std::string s;
  static std::string esc(const std::string& v);
  static std::string num(double v);  // Python json.dumps of a float (repr; NaN/Infinity as Python writes them)
};

}  // namespace x500

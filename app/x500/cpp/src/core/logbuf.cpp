#include "x500/logbuf.hpp"

#include <cstring>

#include "x500/vehicle.hpp"

namespace x500 {

bool write_npy(const std::string& path, const Log& log) {
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  const size_t n = log.rows();
  std::string shape = n == 0 ? "(0,)" : "(" + std::to_string(n) + ", " + std::to_string(log.cols) + ")";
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
  if (n) std::fwrite(log.data.data(), sizeof(double), n * log.cols, f);
  return std::fclose(f) == 0;
}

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

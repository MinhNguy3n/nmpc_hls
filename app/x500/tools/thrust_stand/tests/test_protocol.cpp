// Native test of thrust_stand/protocol.h: valid lines parse, corrupted lines are rejected.
//   g++ -O2 -Wall -o /tmp/test_protocol test_protocol.cpp && /tmp/test_protocol
#include "../thrust_stand/protocol.h"
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

static std::string frame(const std::string &p) {
  char h[4];
  snprintf(h, sizeof h, "%02X", crc8(p.c_str(), p.size()));
  return p + "*" + h;
}

static bool parse(const std::string &l, Cmd *c) {
  char buf[64];
  if (l.size() >= sizeof buf) return false;
  memcpy(buf, l.c_str(), l.size() + 1);
  return parseLine(buf, c) == PARSE_OK;
}

static int fails = 0;
#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); fails++; } } while (0)

// "motion": a command that can raise the throttle
static bool motion(const Cmd &c) {
  return c.type == CMD_MANUAL || c.type == CMD_LIMIT || c.type == CMD_SWEEP || c.type == CMD_STEPS ||
         c.type == CMD_ESCCAL_HIGH;
}

int main() {
  Cmd c;
  // CRC cross-check values (stand_log.py must produce the same)
  printf("crc8 M1200=%02X x=%02X K=%02X ESCCAL_HIGH=%02X\n", crc8("M1200", 5), crc8("x", 1), crc8("K", 1),
         crc8("ESCCAL_HIGH", 11));

  CHECK(parse(frame("x"), &c) && c.type == CMD_STOP);
  CHECK(parse(frame("K"), &c) && c.type == CMD_KEEPALIVE);
  CHECK(parse(frame("M1200"), &c) && c.type == CMD_MANUAL && c.value == 1200);
  CHECK(parse(frame("L2000"), &c) && c.type == CMD_LIMIT && c.value == 2000);
  CHECK(parse(frame("ESCCAL_HIGH"), &c) && c.type == CMD_ESCCAL_HIGH);
  CHECK(parse(frame("Z 500 g"), &c) && c.type == CMD_MARK && std::string(c.text) == " 500 g");
  CHECK(!parse(frame("M0999"), &c));
  CHECK(!parse(frame("M2001"), &c));
  CHECK(!parse(frame("M120"), &c));
  CHECK(!parse(frame("M12000"), &c));
  CHECK(!parse(frame("E"), &c));              // the old one-letter calibration is gone
  CHECK(!parse(frame("Ex"), &c));
  CHECK(!parse(frame("ESCCAL_HIGHX"), &c));
  CHECK(!parse("M1200", &c));                 // no CRC
  CHECK(!parse("M1200*00", &c) || crc8("M1200", 5) == 0);
  CHECK(!parse(frame("M1200").substr(0, 7) + "z", &c));
  CHECK(!parse(std::string("M12\x81") + "0*00", &c));

  // fuzz: corrupt valid lines and count corrupted lines accepted as a motion command
  std::vector<std::string> valid;
  for (const char *p : {"x", "K", "S", "T", "R", "ESCCAL_LOW", "ESCCAL_HIGH", "Z tare", "Z 500 g"}) valid.push_back(frame(p));
  for (int v = 1000; v <= 2000; v += 10) { valid.push_back(frame("M" + std::to_string(v))); valid.push_back(frame("L" + std::to_string(v))); }
  std::mt19937 rng(12345);
  const char *names[] = {"1 bit flip", "2 bit flips", "1-3 bytes replaced", "1 byte dropped", "1 byte inserted", "random line"};
  for (int model = 0; model < 6; model++) {
    long n = 0, accepted = 0, accMotion = 0;
    for (int it = 0; it < 400000; it++) {
      std::string l = valid[rng() % valid.size()];
      std::string orig = l;
      switch (model) {
        case 0: l[rng() % l.size()] ^= (char)(1 << (rng() % 8)); break;
        case 1: for (int k = 0; k < 2; k++) l[rng() % l.size()] ^= (char)(1 << (rng() % 8)); break;
        case 2: { int k = 1 + rng() % 3; for (int j = 0; j < k; j++) l[rng() % l.size()] = (char)(rng() % 256); } break;
        case 3: l.erase(rng() % l.size(), 1); break;
        case 4: l.insert(l.begin() + rng() % (l.size() + 1), (char)(rng() % 256)); break;
        case 5: { int len = 1 + rng() % 12; l.clear(); for (int j = 0; j < len; j++) l += (char)(0x20 + rng() % 95); } break;
      }
      if (l == orig || l.find('\0') != std::string::npos) continue;
      n++;
      if (parse(l, &c)) { accepted++; if (motion(c)) accMotion++; }
    }
    printf("%-20s %7ld corrupted lines: %6ld accepted (%.4f %%), %5ld as a motion command (%.4f %%)\n", names[model], n,
           accepted, 100.0 * accepted / n, accMotion, 100.0 * accMotion / n);
    if (model == 0) CHECK(accepted == 0);  // CRC-8 catches every single-bit error
  }
  printf(fails ? "%d FAILED\n" : "all checks passed\n", fails);
  return fails != 0;
}

// Command lines from the PC to the thrust stand: strict format with a CRC-8.
// Plain C++ without Arduino calls, so it is also compiled and fuzzed on the PC (test_protocol.cpp).
//
// A line is   <payload>*<HH>   followed by '\n', HH = CRC-8 (poly 0x07, init 0) of the payload in
// upper-case hex. Payloads, nothing else:
//   x  S  T  R  K            stop, sweep, step test, reset kill, keep-alive
//   ESCCAL_HIGH ESCCAL_LOW   ESC throttle calibration
//   Mdddd  Ldddd             manual throttle / limit, exactly 4 digits, 1000..2000
//   Z<text>                  marker, 1..30 printable characters
// Any other line, a non-printable byte, a wrong CRC or an overlong line is rejected; the
// firmware treats a rejected line as a stop.
#pragma once
#include <stdint.h>
#include <string.h>

enum CmdType : uint8_t {
  CMD_STOP, CMD_SWEEP, CMD_STEPS, CMD_RESET, CMD_KEEPALIVE,
  CMD_ESCCAL_HIGH, CMD_ESCCAL_LOW, CMD_MANUAL, CMD_LIMIT, CMD_MARK
};
enum ParseErr : uint8_t { PARSE_OK = 0, ERR_CHARS, ERR_FORMAT, ERR_CRC, ERR_GRAMMAR };

struct Cmd {
  CmdType type;
  uint16_t value;    // MANUAL, LIMIT
  const char *text;  // MARK (points into the line)
};

static inline uint8_t crc8(const char *s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) {
    c ^= (uint8_t)s[i];
    for (uint8_t b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static inline int hexDigit(char ch) {
  if (ch >= '0' && ch <= '9') return ch - '0';
  if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
  return -1;
}

static inline bool fourDigits(const char *p, uint16_t *v) {
  uint16_t x = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (p[i] < '0' || p[i] > '9') return false;
    x = (uint16_t)(x * 10 + (p[i] - '0'));
  }
  *v = x;
  return true;
}

// line: NUL-terminated, without the newline. Writes a NUL over the '*' on success.
static inline ParseErr parseLine(char *line, Cmd *out) {
  size_t n = strlen(line);
  for (size_t i = 0; i < n; i++)
    if ((uint8_t)line[i] < 0x20 || (uint8_t)line[i] > 0x7e) return ERR_CHARS;
  if (n < 4 || line[n - 3] != '*') return ERR_FORMAT;
  int h1 = hexDigit(line[n - 2]), h0 = hexDigit(line[n - 1]);
  if (h1 < 0 || h0 < 0) return ERR_FORMAT;
  size_t p = n - 3;  // payload length
  if (memchr(line, '*', p) != NULL) return ERR_FORMAT;
  if (crc8(line, p) != (uint8_t)(h1 * 16 + h0)) return ERR_CRC;
  line[p] = '\0';

  out->value = 0;
  out->text = 0;
  if (p == 1) {
    switch (line[0]) {
      case 'x': out->type = CMD_STOP; return PARSE_OK;
      case 'S': out->type = CMD_SWEEP; return PARSE_OK;
      case 'T': out->type = CMD_STEPS; return PARSE_OK;
      case 'R': out->type = CMD_RESET; return PARSE_OK;
      case 'K': out->type = CMD_KEEPALIVE; return PARSE_OK;
      default: return ERR_GRAMMAR;
    }
  }
  if (strcmp(line, "ESCCAL_HIGH") == 0) { out->type = CMD_ESCCAL_HIGH; return PARSE_OK; }
  if (strcmp(line, "ESCCAL_LOW") == 0) { out->type = CMD_ESCCAL_LOW; return PARSE_OK; }
  if ((line[0] == 'M' || line[0] == 'L') && p == 5) {
    uint16_t v;
    if (!fourDigits(line + 1, &v) || v < 1000 || v > 2000) return ERR_GRAMMAR;
    out->type = (line[0] == 'M') ? CMD_MANUAL : CMD_LIMIT;
    out->value = v;
    return PARSE_OK;
  }
  if (line[0] == 'Z' && p >= 2 && p <= 31) {
    out->type = CMD_MARK;
    out->text = line + 1;
    return PARSE_OK;
  }
  return ERR_GRAMMAR;
}

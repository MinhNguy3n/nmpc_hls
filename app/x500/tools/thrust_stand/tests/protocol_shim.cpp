// C shim so Python tests can call the firmware's own parser (ctypes).
#include "../thrust_stand/protocol.h"
extern "C" int parse_line(const char *in, int *type, int *value) {
  char buf[64];
  size_t n = strlen(in);
  if (n >= sizeof buf) return 99;
  memcpy(buf, in, n + 1);
  Cmd c;
  ParseErr e = parseLine(buf, &c);
  *type = (int)c.type;
  *value = (int)c.value;
  return (int)e;
}

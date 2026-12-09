// x500_link_test: TcpLink (the shell's link client) against a local scripted server, as hil_link.RemoteSolver behaves
// (test_hil_link.py's cases): the config line; a reply with stamps; a timed-out request whose late reply is discarded
// before the next reply is used; an "error" line.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "x500/tcp_link.hpp"

using namespace x500;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond)                                                         \
  do {                                                                      \
    if (cond) {                                                             \
      g_pass++;                                                             \
    } else {                                                                \
      g_fail++;                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    }                                                                       \
  } while (0)

static std::string reply(double u0, double J) {
  std::string s = "u";
  for (int i = 0; i < 75; i++) s += " " + std::to_string(i == 0 ? u0 : 0.0);
  char b[128];
  std::snprintf(b, sizeof b, "\nJrecomputed %.6f\nt_compute_us 20000.0\nt_hw_us 18000.0\nt_srv 1.5 2.5\nend\n", J);
  return s + b;
}

static std::string read_line(int fd) {
  std::string s;
  char c;
  while (recv(fd, &c, 1, 0) == 1) {
    if (c == '\n') return s;
    s += c;
  }
  return s;
}

int main() {
  int ls = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  a.sin_port = 0;
  bind(ls, reinterpret_cast<sockaddr*>(&a), sizeof a);
  listen(ls, 1);
  socklen_t al = sizeof a;
  getsockname(ls, reinterpret_cast<sockaddr*>(&a), &al);
  const int port = ntohs(a.sin_port);
  std::thread srv([ls] {
    const int c = accept(ls, nullptr, nullptr);
    auto put = [c](const std::string& s) { send(c, s.data(), s.size(), MSG_NOSIGNAL); };
    put("config 10 40 25 25 backend=test model=px4cl_test_W8\n");
    read_line(c);  // request 1: answered at once
    put(reply(1.0, 1.0));
    read_line(c);  // request 2: answered 150 ms late (after the 50 ms deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    put(reply(2.0, 2.0));
    read_line(c);  // request 3: answered at once (the late reply 2 is already there before it)
    put(reply(3.0, 3.0));
    read_line(c);  // request 4: an error line
    put("error expected 391 values, got 3\nend\n");
    read_line(c);
    close(c);
  });
  TcpLink link("127.0.0.1:" + std::to_string(port), 0.05);
  CHECK(link.config_line == "config 10 40 25 25 backend=test model=px4cl_test_W8");
  double m = 0;
  link.send("6 1 2 3\n");
  Reply r1 = link.receive(m);
  CHECK(r1.ok && r1.useq[0] == 1.0 && r1.J == 1.0 && r1.t_srv[0] == 1.5 && r1.t_hw_us == 18000.0);
  CHECK(m >= link.t0());
  link.send("0 1 2 3\n");
  Reply r2 = link.receive(m);
  CHECK(!r2.ok && link.timeouts == 1 && link.owed() == 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // the late reply 2 arrives meanwhile
  link.send("0 1 2 3\n");
  Reply r3 = link.receive(m);
  CHECK(r3.ok && r3.useq[0] == 3.0 && r3.J == 3.0 && link.owed() == 0);  // reply 2 discarded, reply 3 used
  link.send("0 1\n");
  bool threw = false;
  try {
    link.receive(m);
  } catch (const std::runtime_error& e) {
    threw = std::string(e.what()).rfind("server: error", 0) == 0;
  }
  CHECK(threw);
  link.send("bye\n");
  srv.join();
  close(ls);
  std::printf("link tests: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}

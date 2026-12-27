// The shell's link to the solve server (hil_link.RemoteSolver over POSIX TCP): the config line on connect, the request
// sent by the tick (send), the reply read by the solver thread within the deadline counted from the send (receive);
// a timed-out request's reply is owed and discarded when it arrives, before the next one is used. ROS-free (tested by
// x500_link_test against a local scripted server).
#pragma once

#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <ctime>
#include <stdexcept>
#include <string>

#include "x500/node_core.hpp"
#include "x500/plan.hpp"
#include "x500/solver_link.hpp"

namespace x500 {

inline double mono_now() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

class SolveTimeout : public std::runtime_error {
 public:
  SolveTimeout() : std::runtime_error("no reply in time") {}
};

class TcpLink : public SolverLink {
 public:
  TcpLink(const std::string& hostport, double timeout_s, double connect_timeout_s = 3.0) : timeout_s_(timeout_s) {
    const auto c = hostport.rfind(':');
    if (c == std::string::npos) throw std::invalid_argument("HOST:PORT expected: " + hostport);
    const std::string host = hostport.substr(0, c), port = hostport.substr(c + 1);
    addrinfo hints{}, *res = nullptr;
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0) throw std::runtime_error("resolve " + hostport);
    for (addrinfo* p = res; p; p = p->ai_next) {
      fd_ = socket(p->ai_family, p->ai_socktype, p->ai_protocol);
      if (fd_ < 0) continue;
      timeval tv{static_cast<time_t>(connect_timeout_s), 0};
      setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
      if (connect(fd_, p->ai_addr, p->ai_addrlen) == 0) break;
      close(fd_);
      fd_ = -1;
    }
    freeaddrinfo(res);
    if (fd_ < 0) throw std::runtime_error("cannot connect to " + hostport);
    int one = 1;
    setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    config_line = readline(mono_now() + connect_timeout_s);
  }
  ~TcpLink() override {
    if (fd_ >= 0) close(fd_);
  }
  TcpLink(const TcpLink&) = delete;
  TcpLink& operator=(const TcpLink&) = delete;

  // RemoteSolver.send: _t0 just before the write
  void send(const std::string& text) override {
    t0_ = mono_now();
    size_t off = 0;
    while (off < text.size()) {
      const ssize_t n = ::send(fd_, text.data() + off, text.size() - off, MSG_NOSIGNAL);
      if (n <= 0) throw std::runtime_error("send failed");
      off += static_cast<size_t>(n);
    }
  }
  // RemoteSolver.receive: rep.ok false on a timeout (the reply is then owed); m_reply = when "end" was read.
  // An "error" line throws (as the Python RuntimeError).
  Reply receive(double& m_reply) override {
    const double deadline = t0_ + timeout_s_;
    Reply rep;
    try {
      while (owed_ > 0) {
        Reply skip;
        read_reply(deadline, skip);
        owed_--;
      }
      read_reply(deadline, rep);
    } catch (const SolveTimeout&) {
      owed_++;
      timeouts++;
      rep = Reply();
      rep.ok = false;
      return rep;
    }
    m_reply = mono_now();
    rep.ok = true;
    return rep;
  }
  double t0() const override { return t0_; }
  long owed() const { return owed_; }

 private:
  std::string readline(double deadline) {
    for (;;) {
      const auto nl = buf_.find('\n');
      if (nl != std::string::npos) {
        std::string line = buf_.substr(0, nl);
        buf_.erase(0, nl + 1);
        return line;
      }
      const double left = deadline - mono_now();
      if (left <= 0) throw SolveTimeout();
      pollfd p{fd_, POLLIN, 0};
      const int r = poll(&p, 1, static_cast<int>(std::ceil(left * 1e3)));
      if (r == 0) continue;  // the deadline is re-checked above
      if (r < 0) {
        if (errno == EINTR) continue;
        throw std::runtime_error("poll failed");
      }
      char chunk[65536];
      const ssize_t n = recv(fd_, chunk, sizeof chunk, 0);
      if (n == 0) throw std::runtime_error("server closed the connection");
      if (n < 0) {
        if (errno == EINTR || errno == EAGAIN) continue;
        throw std::runtime_error("recv failed");
      }
      buf_.append(chunk, static_cast<size_t>(n));
    }
  }
  void read_reply(double deadline, Reply& rep) {
    for (;;)
      if (parse_reply_line(readline(deadline), rep)) return;
  }
  int fd_ = -1;
  double timeout_s_, t0_ = 0.0;
  long owed_ = 0;
  std::string buf_;
};

}  // namespace x500

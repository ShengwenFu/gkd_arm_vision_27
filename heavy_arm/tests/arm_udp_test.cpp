#include "io/arm_udp.hpp"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

namespace
{
void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

// Independent raw sockets stand in for the controller's separate TX/RX ports.
struct Peer
{
  int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in addr{};
  Peer()
  {
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof(addr);
    auto * sa = reinterpret_cast<sockaddr *>(&addr);
    check(::bind(fd, sa, len) == 0 && ::getsockname(fd, sa, &len) == 0, "loopback bind");
  }
  ~Peer() { ::close(fd); }
  void send(const sockaddr_in & to, const void * data, size_t size) const
  {
    const auto * sa = reinterpret_cast<const sockaddr *>(&to);
    check(::sendto(fd, data, size, 0, sa, sizeof(to)) == static_cast<ssize_t>(size), "sendto");
  }
};

struct ConfigFile
{
  std::string path = "arm_udp_test_" + std::to_string(::getpid()) + ".yaml";
  ~ConfigFile() { std::remove(path.c_str()); }
};

void test_udp()
{
  Peer tx, rx;
  const auto vision = Peer().addr;  // Return the ephemeral port before ArmUdp binds it.
  ConfigFile cfg;
  std::ofstream(cfg.path) << "local_ip: 127.0.0.1\nlocal_port: " << ntohs(vision.sin_port)
                          << "\npeer_ip: 127.0.0.1\npeer_port: " << ntohs(rx.addr.sin_port)
                          << "\nfeedback_port: " << ntohs(tx.addr.sin_port) << '\n';
  io::ArmUdp udp(cfg.path);
  check(!udp.receive(), "empty read must not block or synthesize a pose");

  // Known little-endian fixture independent of the production codec.
  const std::array<unsigned char, 32> wire = {0, 0, 0x80, 0x3f, 0, 0, 0x00, 0xbf, 0, 0, 0x80, 0x3e,
                                              0, 0, 0x00, 0xbe, 0, 0, 0x80, 0xbf, 0, 0, 0x00, 0x3f,
                                              0, 0, 0x80, 0xbe, 0, 0, 0x00, 0x3e};
  tools::Joints q;
  q << 1, -0.5, 0.25, -0.125, -1, 0.5, -0.25, 0.125;
  std::array<unsigned char, 64> zeros{};
  rx.send(vision, wire.data(), wire.size());  // Unexpected source port.
  tx.send(vision, wire.data(), 0);
  tx.send(vision, wire.data(), 31);
  tx.send(vision, zeros.data(), 33);
  tx.send(vision, zeros.data(), 64);
  auto invalid = wire;
  invalid[31] = 0x7f;
  invalid[30] = 0xc0;
  tx.send(vision, invalid.data(), invalid.size());  // NaN
  invalid[30] = 0x80;
  tx.send(vision, invalid.data(), invalid.size());  // +Inf
  // sendto() can return before local delivery on macOS. Sample after the burst,
  // as the vision loop does, without making the nonblocking API wait for a packet.
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  check(!udp.receive(), "invalid datagram accepted");

  tx.send(vision, zeros.data(), 32);
  tx.send(vision, wire.data(), wire.size());
  tx.send(vision, invalid.data(), invalid.size());
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  const auto actual = udp.receive();
  check(actual.has_value(), "missing feedback after loopback burst");
  check(*actual == q, "expected last valid feedback in L1..L4,R1..R4 order");
  check(!udp.receive(), "old sample reused");
  for (double bad :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::max()}) {
    auto target = q;
    target[3] = bad;
    try {
      udp.send(target);
      throw std::runtime_error("invalid target sent");
    } catch (const std::invalid_argument &) {
    }
  }
  udp.send(q);
  pollfd pfd{rx.fd, POLLIN, 0};
  check(::poll(&pfd, 1, 1000) == 1, "missing target");
  sockaddr_in from{};
  socklen_t len = sizeof(from);
  const auto n = ::recvfrom(
    rx.fd, zeros.data(), zeros.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &len);
  check(n == 32 && from.sin_port == vision.sin_port, "wrong target size or source");
  check(std::equal(wire.begin(), wire.end(), zeros.begin()), "wrong target encoding");
}
}  // namespace

int main()
{
  try {
    test_udp();
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

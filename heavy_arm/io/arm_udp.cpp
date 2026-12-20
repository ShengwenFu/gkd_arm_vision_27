#include "arm_udp.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>

namespace io
{
namespace
{
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
constexpr size_t packet_size = 8 * sizeof(float);
static_assert(tools::Joints::SizeAtCompileTime == 8);

in_port_t port(const YAML::Node & yaml, const char * key)
{
  const int value = yaml[key].as<int>();
  if (value < 1 || value > 65535) throw std::invalid_argument(std::string("UDP 端口无效 ") + key);
  return htons(static_cast<uint16_t>(value));
}

sockaddr_in address(const std::string & ip, in_port_t port_number)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = port_number;
  if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1)
    throw std::invalid_argument("UDP IPv4 地址无效 " + ip);
  return addr;
}

// Serialize explicitly so neither Eigen's scalar type nor host byte order leaks onto the wire.
tools::Joints decode(const uint8_t * bytes)
{
  tools::Joints q;
  for (int i = 0; i < q.size(); ++i) {
    uint32_t bits = 0;
    for (int j = 0; j < 4; ++j) bits |= uint32_t(bytes[4 * i + j]) << (8 * j);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    q[i] = value;
  }
  return q;
}

std::array<uint8_t, packet_size> encode(const tools::Joints & q)
{
  std::array<uint8_t, packet_size> bytes{};
  for (int i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || std::abs(q[i]) > std::numeric_limits<float>::max())
      throw std::invalid_argument("UDP 目标角无法表示为有限 float32");
    const float value = static_cast<float>(q[i]);
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (int j = 0; j < 4; ++j) bytes[4 * i + j] = static_cast<uint8_t>(bits >> (8 * j));
  }
  return bytes;
}
}  // namespace

ArmUdp::ArmUdp(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  const auto local = address(yaml["local_ip"].as<std::string>(), port(yaml, "local_port"));
  peer_ = address(yaml["peer_ip"].as<std::string>(), port(yaml, "peer_port"));
  feedback_port_ = yaml["feedback_port"] ? port(yaml, "feedback_port") : peer_.sin_port;
  if (peer_.sin_addr.s_addr == INADDR_ANY) throw std::invalid_argument("请指定电控 IPv4 地址");
  if (peer_.sin_addr.s_addr == local.sin_addr.s_addr && peer_.sin_port == local.sin_port)
    throw std::invalid_argument("视觉和电控不能使用同一 UDP 地址和端口");

  fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd_ < 0) throw std::system_error(errno, std::generic_category(), "UDP socket");
  if (::bind(fd_, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) < 0) {
    const int error = errno;
    ::close(fd_);
    throw std::system_error(error, std::generic_category(), "UDP bind " + config_path);
  }
}

ArmUdp::~ArmUdp() { ::close(fd_); }

std::optional<tools::Joints> ArmUdp::receive()
{
  std::optional<tools::Joints> last;
  // One extra byte distinguishes oversized (possibly truncated) packets from valid packets.
  std::array<uint8_t, packet_size + 1> bytes{};
  // Bound the work per image even if a sender produces packets continuously.
  for (int n = 0; n < 256; ++n) {
    sockaddr_in from{};
    socklen_t len = sizeof(from);
    const auto size = ::recvfrom(
      fd_, bytes.data(), bytes.size(), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &len);
    if (size < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      if (errno == EINTR) continue;
      throw std::system_error(errno, std::generic_category(), "UDP recvfrom");
    }
    if (
      size != static_cast<ssize_t>(packet_size) || from.sin_addr.s_addr != peer_.sin_addr.s_addr ||
      from.sin_port != feedback_port_)
      continue;
    const auto q = decode(bytes.data());
    if (q.allFinite()) last = q;
  }
  return last;
}

void ArmUdp::send(const tools::Joints & target) const
{
  const auto bytes = encode(target);
  ssize_t size;
  do {
    size = ::sendto(
      fd_, bytes.data(), bytes.size(), MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&peer_),
      sizeof(peer_));
  } while (size < 0 && errno == EINTR);
  if (size < 0) throw std::system_error(errno, std::generic_category(), "UDP sendto");
  if (size != static_cast<ssize_t>(bytes.size())) throw std::runtime_error("UDP 发送长度异常");
}
}  // namespace io

#ifndef IO__ARM_UDP_HPP
#define IO__ARM_UDP_HPP

#include <netinet/in.h>

#include <optional>
#include <string>

#include "tools/config.hpp"

namespace io
{
// One IPv4 socket, one controller peer. The wire format in both directions is
// eight little-endian binary32 angles in radians, L_J1..4 followed by R_J1..4.
class ArmUdp
{
public:
  explicit ArmUdp(const std::string & config_path);
  ~ArmUdp();
  ArmUdp(const ArmUdp &) = delete;
  ArmUdp & operator=(const ArmUdp &) = delete;

  // Nonblocking. Consume queued feedback once, keeping the last valid arrival.
  std::optional<tools::Joints> receive();
  void send(const tools::Joints & target) const;

private:
  int fd_ = -1;
  sockaddr_in peer_{};
  in_port_t feedback_port_{};
};
}  // namespace io
#endif

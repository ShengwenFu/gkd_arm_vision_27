#ifndef TASKS__ARM__KINEMATICS_HPP
#define TASKS__ARM__KINEMATICS_HPP

#include "tools/config.hpp"

namespace arm
{
class Kinematics
{
public:
  explicit Kinematics(const tools::Config & config);
  tools::Joints solve(const tools::Point & centre, double yaw = 0, double pitch = 0) const;

private:
  tools::Config config_;
};
}  // namespace arm
#endif

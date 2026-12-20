#ifndef TASKS__ARM__JOINT_REFERENCE_HPP
#define TASKS__ARM__JOINT_REFERENCE_HPP

#include <cmath>
#include <stdexcept>

#include "tools/config.hpp"

namespace arm
{
// Advance all axes by the same fraction so neither wrist reaches the lip early.
// Units are radians, radians/second and seconds. Returns true while motion is pending.
inline bool advance_reference(
  tools::Joints & reference, const tools::Joints & target, double max_speed, double dt)
{
  const double step = max_speed * dt;
  if (!(max_speed > 0 && dt > 0 && step > 0 && std::isfinite(step)))
    throw std::invalid_argument("关节限速与时间步长必须是有限正数");
  const tools::Joints delta = target - reference;
  if (!delta.allFinite()) throw std::invalid_argument("关节参考值无效");
  const double span = delta.cwiseAbs().maxCoeff();
  if (span <= step) {
    reference = target;
    return false;
  }
  reference += delta * (step / span);
  return true;
}
}  // namespace arm
#endif

#include "kinematics.hpp"

#include <cmath>
#include <stdexcept>

namespace arm
{
using tools::Point;
Kinematics::Kinematics(const tools::Config & config) : config_(config) {}

tools::Joints Kinematics::solve(const Point & centre, double yaw, double pitch) const
{
  if (!centre.allFinite() || !std::isfinite(yaw) || !std::isfinite(pitch))
    throw std::invalid_argument("目标位姿无效");
  const auto axes =
    Eigen::AngleAxisd(yaw, Point::UnitZ()) * Eigen::AngleAxisd(pitch, Point::UnitX());
  tools::Joints q;
  for (int i = 0; i < 2; ++i) {
    const auto & [origin, u, v, t] = config_.arms[i];
    const Point p = centre + axes * config_.grips[i] - origin;
    const double dx = u.x() + v.x() + t.x();
    if (std::hypot(p.x(), p.y()) <= std::abs(dx)) throw std::domain_error("圆槽过于靠近回转轴");
    const double radial = std::sqrt(p.head<2>().squaredNorm() - dx * dx);
    const double j1 = std::atan2(p.y(), p.x()) - std::atan2(radial, dx);
    const double tool = t.tail<2>().norm();
    const double forward = radial - tool * std::sin(pitch);
    const double z = p.z() + tool * std::cos(pitch);
    const double a = u.tail<2>().norm(), b = v.tail<2>().norm();
    const double cosine = (forward * forward + z * z - a * a - b * b) / (2 * a * b);
    if (std::abs(cosine) > 1) throw std::domain_error("圆槽超出双臂工作范围");
    // Keep the same elbow branch throughout the approach and the pitched handoff.
    const double bend = -std::acos(cosine);
    const double offset = std::atan2(u.z(), u.y());
    const double j2 =
      std::atan2(z, forward) - std::atan2(b * std::sin(bend), a + b * std::cos(bend)) - offset;
    const double j3 = bend + offset - std::atan2(v.z(), v.y());
    const double j4 = pitch - std::atan2(t.y(), -t.z()) - j2 - j3;
    q.segment<4>(4 * i) << j1, j2, j3, j4;
  }
  if (
    !q.allFinite() || (q.array() < config_.lower.array()).any() ||
    (q.array() > config_.upper.array()).any())
    throw std::domain_error("轨迹超出关节限位");
  return q;
}
}  // namespace arm

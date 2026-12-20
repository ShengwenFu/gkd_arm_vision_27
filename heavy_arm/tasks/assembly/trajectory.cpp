#include "trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace assembly
{
using tools::Point;
Trajectory::Trajectory(const tools::Config & config, const vision::Pose & pickup)
: pickup_(pickup), dock_(config.dock), pitch_(config.pitch), hover_(config.hover)
{
  const Eigen::AngleAxisd receiver(pitch_, Point::UnitX());
  lifted_ = pickup_.centre + Point(0, -0.030, 0.089);
  high_ = dock_ + receiver * Point(0, 0.085, 0);
  clear_ = dock_ + receiver * Point(0, 0, 0.090);
  transit_ = (lifted_ + high_) * 0.5 + Point(0, 0, 0.048);
}

tools::Joints Trajectory::sample(
  const arm::Kinematics & ik, int stage, double u, const vision::Pose & live) const
{
  if (!(u >= 0 && u <= 1)) throw std::invalid_argument("轨迹进度无效");
  switch (stage) {
    case Insert:
      return ik.solve(live.centre + Point(0, 0, hover_ * (1 - u)), live.yaw);
    case Grip:
      return ik.solve(pickup_.centre, pickup_.yaw);
    case Lift: {
      // Clear the lip before retracting toward the vehicle.
      Point p = pickup_.centre + u * (lifted_ - pickup_.centre);
      p.y() = pickup_.centre.y() - 0.030 * std::pow(std::max(0., (u - 0.22) / 0.78), 1.6);
      return ik.solve(p, pickup_.yaw);
    }
    case Transfer:
      return ik.solve(
        (1 - u) * (1 - u) * lifted_ + 2 * u * (1 - u) * transit_ + u * u * high_,
        (1 - u) * pickup_.yaw, u * pitch_);
    case Seat:
      return ik.solve(high_ + u * (dock_ - high_), 0, pitch_);
    case Release:
      return ik.solve(dock_, 0, pitch_);
    case Retract:
      return ik.solve(dock_ + u * (clear_ - dock_), 0, pitch_);
    default:
      throw std::invalid_argument("装配阶段无效");
  }
}

void Trajectory::validate(const arm::Kinematics & ik) const
{
  for (int stage = Insert; stage <= Retract; ++stage)
    for (int i = 0; i <= 20; ++i) sample(ik, stage, i / 20., pickup_);
}
}  // namespace assembly

#ifndef TASKS__VISION__POSE_SOLVER_HPP
#define TASKS__VISION__POSE_SOLVER_HPP

#include "marker_detector.hpp"

namespace vision
{
struct Pose
{
  tools::Point centre;
  double yaw;
};

class PoseSolver
{
public:
  explicit PoseSolver(const tools::Config & config);
  Pose solve(const Tags & tags, const Eigen::Matrix4d & camera_in_base) const;

private:
  tools::Config config_;
  std::array<tools::Point, 8> corners_;
};
}  // namespace vision
#endif

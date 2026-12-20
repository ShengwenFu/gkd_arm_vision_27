#ifndef TASKS__ASSEMBLY__TRAJECTORY_HPP
#define TASKS__ASSEMBLY__TRAJECTORY_HPP

#include "tasks/arm/kinematics.hpp"
#include "tasks/vision/pose_solver.hpp"

namespace assembly
{
// Stage numbers also index the operator display. Only Insert through Retract have timed paths.
class Trajectory
{
public:
  enum Stage
  {
    Idle,
    Approach,
    Insert,
    Grip,
    Lift,
    Transfer,
    Seat,
    Release,
    Retract,
    Complete
  };
  inline static constexpr std::array<double, 7> durations = {1, 0.15, 1.35, 3, 1.6, 0.16, 1.35};
  Trajectory(const tools::Config & config, const vision::Pose & pickup);
  tools::Joints sample(
    const arm::Kinematics & ik, int stage, double u, const vision::Pose & live) const;
  void validate(const arm::Kinematics & ik) const;

private:
  vision::Pose pickup_;
  tools::Point lifted_, high_, transit_, dock_, clear_;
  double pitch_, hover_;
};
}  // namespace assembly
#endif

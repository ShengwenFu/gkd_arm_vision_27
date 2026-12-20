#ifndef TASKS__VISION__VISUAL_SERVO_HPP
#define TASKS__VISION__VISUAL_SERVO_HPP

#include <optional>
#include <string>

#include "pose_solver.hpp"
#include "tasks/arm/kinematics.hpp"

namespace vision
{
struct Observation
{
  double time = 0;
  std::optional<Pose> pose;
  std::string error;
};

struct ServoCommand
{
  bool hold = false;
  bool interrupt = false;
  bool stale = false;
  std::optional<tools::Joints> target;
};

struct ServoState
{
  double next_sample = 0;
  int frames = 0, valid_frames = 0;
  bool settled = false;
  std::optional<Pose> estimate;
  std::optional<tools::Joints> retract;
  std::string warning;
};

// Inputs are measured poses in base coordinates, eight measured angles and one monotonic clock.
class VisualServo
{
public:
  explicit VisualServo(const tools::Config & config);
  void reset(double now, const std::optional<Pose> & initial = std::nullopt);
  void request_frame(double now);
  bool due(double now) const;
  const ServoState & state() const { return state_; }
  tools::Joints validate(double now, const Observation & frame) const;
  ServoCommand update(
    double now, const Observation & frame, const tools::Joints & actual, bool dragging,
    bool inserting);
  void begin_insertion();

private:
  double displacement(const Pose & a, const Pose & b) const;
  void interrupt(ServoCommand & out);
  arm::Kinematics ik_;
  std::array<tools::Point, 2> grips_;
  double hover_;
  ServoState state_;
  std::optional<Pose> anchor_;
  std::optional<double> last_frame_;
  double still_since_ = 0;
};
}  // namespace vision
#endif

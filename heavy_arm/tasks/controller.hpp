#ifndef TASKS__CONTROLLER_HPP
#define TASKS__CONTROLLER_HPP

#include <optional>
#include <variant>

#include "tasks/assembly/assembly.hpp"

namespace heavy
{
// One exposure. Pixels must be RGB CV_8UC3. A UI that already detected the tags
// can pass them instead. Optional T_base_camera belongs to this same exposure.
struct Frame
{
  double time;
  std::variant<cv::Mat, vision::Tags> data;
  std::optional<Eigen::Matrix4d> camera_in_base = std::nullopt;
};

// Keep one controller per pair of arms. Both clocks are in monotonic seconds.
class Controller
{
public:
  explicit Controller(const tools::Config & config);
  bool needs_frame(assembly::Event event, double now) const;
  assembly::Command update(
    assembly::Event event, const assembly::Feedback & feedback,
    const std::optional<Frame> & frame = std::nullopt);

  const assembly::State & state() const { return assembly_.state(); }
  const vision::ServoState & servo() const { return assembly_.servo(); }

  // Read-only operations for image overlays. They never advance the state machine.
  vision::Tags detect_rgb(const cv::Mat & rgb) const;
  vision::Pose locate(const vision::Tags & tags, const Eigen::Matrix4d & camera_in_base) const;

private:
  Eigen::Matrix4d fixed_camera_in_base_;
  vision::MarkerDetector detector_;
  vision::PoseSolver solver_;
  assembly::Assembly assembly_;
};
}  // namespace heavy
#endif

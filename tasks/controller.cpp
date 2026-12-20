#include "controller.hpp"

#include <stdexcept>

namespace heavy
{
using assembly::Event;

Controller::Controller(const tools::Config & config)
: fixed_camera_in_base_(config.camera_in_base),
  detector_(config),
  solver_(config),
  assembly_(config)
{
}

bool Controller::needs_frame(Event event, double now) const
{
  return event == Event::Start || event == Event::LiftOnly ||
         (event == Event::Tick && assembly_.needs_frame(now));
}

vision::Tags Controller::detect_rgb(const cv::Mat & rgb) const
{
  return detector_.detect(rgb, true);
}

vision::Pose Controller::locate(
  const vision::Tags & tags, const Eigen::Matrix4d & camera_in_base) const
{
  return solver_.solve(tags, camera_in_base);
}

assembly::Command Controller::update(
  Event event, const assembly::Feedback & feedback, const std::optional<Frame> & frame)
{
  vision::Observation observation;
  if (needs_frame(event, feedback.now)) {
    // Report missing or rejected exposures to the servo so it can hold or recover.
    if (!frame) {
      observation.error = "缺少相机画面";
    } else {
      observation.time = frame->time;
      const auto & camera = frame->camera_in_base ? *frame->camera_in_base : fixed_camera_in_base_;
      try {
        if (const auto * rgb = std::get_if<cv::Mat>(&frame->data))
          observation.pose = locate(detect_rgb(*rgb), camera);
        else
          observation.pose = locate(std::get<vision::Tags>(frame->data), camera);
      } catch (const std::exception & e) {
        observation.error = e.what();
      }
    }
  }
  return assembly_.step(event, feedback, observation);
}
}  // namespace heavy

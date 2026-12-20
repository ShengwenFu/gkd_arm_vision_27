#include "visual_servo.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vision
{
namespace
{
constexpr double period = 0.05;
constexpr double rad = 0.017453292519943295;
constexpr double settle_time = 0.25;
constexpr double settle_drift = 0.0008;
constexpr double interrupt_drift = 0.0013;
constexpr double deadband = 0.00045;
bool expired(double now, double time)
{
  return !std::isfinite(time) || time > now + 1e-9 || now - time >= period;
}
}  // namespace

VisualServo::VisualServo(const tools::Config & config)
: ik_(config), grips_(config.grips), hover_(config.hover)
{
}

void VisualServo::reset(double now, const std::optional<Pose> & initial)
{
  state_ = {};
  state_.estimate = initial;
  anchor_.reset();
  last_frame_.reset();
  still_since_ = now;
  request_frame(now);
}

void VisualServo::request_frame(double now)
{
  // Simulation time can be frozen between a pause and resume. Don't sample the same exposure twice.
  if (!last_frame_ || now > *last_frame_) state_.next_sample = now;
}
bool VisualServo::due(double now) const { return now >= state_.next_sample - 1e-9; }

double VisualServo::displacement(const Pose & a, const Pose & b) const
{
  // A pure yaw change moves the two outer sockets even if the marker midpoint is stationary.
  const Eigen::AngleAxisd ra(a.yaw, tools::Point::UnitZ()), rb(b.yaw, tools::Point::UnitZ());
  double largest = 0;
  for (const auto & p : grips_)
    largest = std::max(largest, (a.centre - b.centre + ra * p - rb * p).norm());
  return largest;
}

tools::Joints VisualServo::validate(double now, const Observation & frame) const
{
  if (!frame.pose) throw std::domain_error(frame.error.empty() ? "没有有效标记" : frame.error);
  if (expired(now, frame.time)) throw std::domain_error("视觉帧已过期或时间无效");
  const auto & p = *frame.pose;
  auto q = ik_.solve(p.centre + tools::Point(0, 0, hover_), p.yaw);
  ik_.solve(p.centre, p.yaw);
  return q;
}

void VisualServo::begin_insertion()
{
  if (!state_.settled || !state_.estimate) throw std::logic_error("双槽尚未稳定对齐");
  anchor_ = state_.estimate;
}

void VisualServo::interrupt(ServoCommand & out)
{
  // Never chase laterally through the lip. Recover along the original insertion axes first.
  out.hold = out.interrupt = true;
  state_.retract = ik_.solve(anchor_->centre + tools::Point(0, 0, hover_), anchor_->yaw);
  anchor_.reset();
  state_.settled = false;
}

ServoCommand VisualServo::update(
  double now, const Observation & frame, const tools::Joints & actual, bool dragging,
  bool inserting)
{
  ServoCommand out;
  if (!due(now)) return out;
  if (inserting && (!anchor_ || !state_.estimate)) throw std::logic_error("缺少入槽基准");
  state_.next_sample = now + period;
  ++state_.frames;
  tools::Joints target;
  try {
    target = validate(now, frame);
    if (last_frame_ && frame.time <= *last_frame_) throw std::domain_error("视觉帧重复或乱序");
    if (!actual.allFinite()) throw std::domain_error("关节反馈无效");
    last_frame_ = frame.time;
  } catch (const std::logic_error & e) {
    out.stale =
      frame.pose && (expired(now, frame.time) || (last_frame_ && frame.time <= *last_frame_));
    if (inserting) interrupt(out);
    out.hold = out.hold || state_.valid_frames > 0 || state_.warning.empty();
    state_.warning = e.what();
    state_.valid_frames = 0;
    state_.settled = false;
    state_.estimate.reset();
    anchor_.reset();
    return out;
  }
  if (++state_.valid_frames < 2) {
    state_.warning = "正在确认双标记";
    return out;
  }
  state_.warning.clear();
  const auto & pose = *frame.pose;
  if (inserting) {
    if (displacement(pose, *anchor_) <= interrupt_drift) {
      if (displacement(pose, *state_.estimate) > deadband) state_.estimate = pose;
      return out;
    }
    interrupt(out);
  }
  state_.estimate = pose;
  if (state_.retract) {
    out.target = state_.retract;
    if ((actual - *state_.retract).cwiseAbs().maxCoeff() < 0.15 * rad) state_.retract.reset();
    return out;
  }
  out.target = target;
  if (
    dragging || !anchor_ || displacement(pose, *anchor_) > settle_drift ||
    (actual - target).cwiseAbs().maxCoeff() > 0.10 * rad) {
    still_since_ = now;
    anchor_ = pose;
  }
  state_.settled = now - still_since_ >= settle_time - 1e-9;
  return out;
}
}  // namespace vision

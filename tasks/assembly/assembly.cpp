#include "assembly.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace assembly
{
namespace
{
constexpr double rad = 0.017453292519943295;
double smooth(double u) { return u * u * (3 - 2 * u); }

bool close_enough(const std::array<double, 2> & gaps, double max_gap)
{
  return std::all_of(
    gaps.begin(), gaps.end(), [max_gap](double v) { return v >= 0 && v <= max_gap; });
}
}  // namespace

bool InterfaceError::within(double metres, double radians) const
{
  return distance >= 0 && distance <= metres && angle >= 0 && angle <= radians;
}

Assembly::Assembly(const tools::Config & config) : config_(config), ik_(config), servo_(config) {}

void Assembly::reset(double now)
{
  state_ = {};
  servo_.reset(now);
  plan_.reset();
  begin_ = paused_at_ = now;
}

bool Assembly::needs_frame(double now) const
{
  return state_.tracking && !state_.paused && servo_.due(now);
}

void Assembly::enter(Trajectory::Stage next, double now, Command & out)
{
  state_.stage = next;
  begin_ = now;
  out.entered = true;
  if (next == Trajectory::Transfer && state_.lift_only) {
    state_.paused = true;
    paused_at_ = now;
  }
}

void Assembly::fail(const std::string & message, Command & out)
{
  state_.error = message;
  state_.tracking = false;
  out.target.reset();
  out.hold = true;
  out.attract = false;
}

void Assembly::plan()
{
  Trajectory candidate(config_, servo().estimate.value());
  candidate.validate(ik_);
  plan_ = candidate;
}

Command Assembly::step(Event event, const Feedback & f, const vision::Observation & frame)
{
  Command out;
  if (!std::isfinite(f.now)) throw std::invalid_argument("控制时间无效");
  if (event == Event::Reset) {
    reset(f.now);
    return out;
  }
  if (event == Event::TogglePause) {
    state_.paused = !state_.paused;
    if (state_.paused)
      paused_at_ = f.now;
    else {
      begin_ += f.now - paused_at_;
      if (state_.stage == Trajectory::Transfer) state_.lift_only = false;
      if (state_.tracking) servo_.request_frame(f.now);
    }
    return out;
  }
  const bool start = event == Event::Start || event == Event::LiftOnly;
  if (
    state_.paused || (event != Event::Tick && state_.stage != Trajectory::Idle) ||
    (start && f.dragging)) {
    out.accepted = false;
    return out;
  }
  if (event == Event::Follow || event == Event::Manual) {
    reset(f.now);
    state_.tracking = event == Event::Follow;
    out.hold = true;
    return out;
  }
  if (start) {
    out.hold = true;
    try {
      servo_.validate(f.now, frame);
      if (!f.continuous) throw std::domain_error("取件需要连续相机画面");
    } catch (const std::logic_error & e) {
      out.accepted = false;
      if (!state_.tracking) fail(e.what(), out);
      return out;
    }
    reset(f.now);
    servo_.reset(f.now, frame.pose);
    state_.tracking = true;
    state_.lift_only = event == Event::LiftOnly;
    state_.started = f.now;
    enter(Trajectory::Approach, f.now, out);
    return out;
  }
  if (!state_.tracking && !state_.running()) return out;
  if (!f.actual.allFinite() || !f.reference.allFinite()) {
    fail("关节反馈无效", out);
    return out;
  }
  try {
    const bool fresh = needs_frame(f.now);
    if (fresh) track(f, frame, out);
    if (state_.running() && state_.stage >= Trajectory::Insert) advance(f, fresh, out);
  } catch (const std::logic_error & e) {
    fail(e.what(), out);
  }
  return out;
}

void Assembly::track(const Feedback & f, const vision::Observation & frame, Command & out)
{
  const auto cmd =
    servo_.update(f.now, frame, f.actual, f.dragging, state_.stage == Trajectory::Insert);
  out.hold = cmd.hold;
  out.target = cmd.target;
  if (cmd.stale && state_.running()) return fail(servo().warning, out);
  if (cmd.interrupt) {
    out.attract = false;
    state_.stage = Trajectory::Approach;
    state_.checked = false;
    plan_.reset();
    return;
  }
  if (state_.stage != Trajectory::Approach || !servo().settled) return;
  if (!f.poles_ok) return fail("电磁铁组不完整，未入槽", out);
  plan();
  servo_.begin_insertion();
  state_.checked = true;
  enter(Trajectory::Insert, f.now, out);
}

void Assembly::advance(const Feedback & f, bool fresh, Command & out)
{
  using T = Trajectory;
  const auto stage = state_.stage;
  const double elapsed = f.now - begin_;
  const double duration = T::durations.at(stage - T::Insert);
  const double u = std::clamp(elapsed / duration, 0., 1.);
  out.target = plan_.value().sample(ik_, stage, smooth(u), servo().estimate.value());
  if (stage == T::Insert) {
    if (!f.poles_ok) return fail("电磁铁组不完整，未吸取", out);
    out.attract = true;
  }
  if (
    stage >= T::Grip && stage <= T::Release &&
    (!f.held || !close_enough(f.gaps, 0.005) || !f.poles_ok)) {
    out.grips = false;
    return fail("吸合偏差过大，已停止搬运", out);
  }
  if (stage == T::Retract) {
    if (!f.seated) return fail("车端固定失效，已停止回收", out);
    if (u >= 0.5) {
      if (!(f.depth[0] <= -0.008 && f.depth[1] <= -0.008))
        return fail("末端尚未退出圆槽，接收座已停止", out);
      out.receiver = -config_.receiver_stroke * smooth(std::min(1., (u - 0.50) / 0.48));
    }
  }
  if (elapsed < duration + 0.40) return;
  const bool moving = (*out.target - f.reference).cwiseAbs().maxCoeff() > 1e-12;
  if (
    (moving && stage != T::Insert) || (f.actual - *out.target).cwiseAbs().maxCoeff() > 1.3 * rad) {
    if (elapsed > duration + 2.5) fail("关节未到位，请检查姿态与接触", out);
    return;
  }
  switch (stage) {
    case T::Insert:
      // Require an accepted observation on this very tick before closing the two grips.
      if (!fresh || servo().valid_frames < 2 || !servo().warning.empty()) return;
      for (int i = 0; i < 2; ++i) {
        if (
          !(std::abs(f.depth[i] - config_.insert_depth) <= 0.0015 && f.radial[i] >= 0 &&
            f.radial[i] <= 0.0015 && f.alignment[i] >= std::cos(3 * rad)) ||
          !close_enough(f.gaps, 0.002))
          return fail("双臂未同时插入两侧圆槽，未吸取", out);
      }
      if (!(f.pull[0] > 0 && f.pull[1] > 0)) return fail("电磁铁组不完整，未吸取", out);
      plan();
      state_.tracking = false;
      out.attract = false;
      out.grips = true;
      break;
    case T::Lift:
      if (!(f.lift >= 0.07)) return fail("移动端未离开平台，已停止搬运", out);
      break;
    case T::Seat:
      if (!f.seat.within(0.004, 3 * rad)) return fail("安装位偏差过大，保留两组电磁铁吸合", out);
      out.seat = true;
      break;
    case T::Release:
      if (!f.seated || !f.seat.within(0.001, rad))
        return fail("车端尚未固定，保留两组电磁铁吸合", out);
      out.grips = false;
      break;
    case T::Retract:
      if (!f.seated || !f.fitted.within(0.001, rad)) return fail("装配后检查未通过", out);
      break;
    default:
      break;
  }
  enter(static_cast<T::Stage>(stage + 1), f.now, out);
}
}  // namespace assembly

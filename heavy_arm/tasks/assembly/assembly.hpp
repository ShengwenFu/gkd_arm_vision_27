#ifndef TASKS__ASSEMBLY__ASSEMBLY_HPP
#define TASKS__ASSEMBLY__ASSEMBLY_HPP

#include <optional>
#include <string>

#include "tasks/vision/visual_servo.hpp"
#include "trajectory.hpp"

namespace assembly
{
enum class Event
{
  Tick,
  Reset,
  Follow,
  Manual,
  Start,
  LiftOnly,
  TogglePause
};

struct InterfaceError
{
  double distance = 0, angle = 0;
  bool within(double metres, double radians) const;
};

// Times in seconds. Joints in radians, ordered L_J1..4 then R_J1..4.
// actual is measured, reference is the last rate-limited setpoint.
struct Feedback
{
  double now = 0;
  tools::Joints actual = tools::Joints::Zero(), reference = tools::Joints::Zero();
  bool dragging = false, continuous = false, poles_ok = false, held = false, seated = false;
  // Left/right socket metrics. Lengths in m, alignment is a cosine, pull in N.
  std::array<double, 2> depth{}, radial{}, alignment{}, gaps{}, pull{};
  double lift = 0;
  InterfaceError seat, fitted;
};

// Apply hold first, then target if present (e.g. withdrawing along the old guides).
// An unset actuator field leaves the corresponding physical state unchanged.
struct Command
{
  bool accepted = true, entered = false, hold = false;
  std::optional<tools::Joints> target;  // Joint-space goal in rad, before rate limiting.
  std::optional<bool> attract, grips, seat;
  std::optional<double> receiver;
};

struct State
{
  Trajectory::Stage stage = Trajectory::Idle;
  bool tracking = false, paused = false, lift_only = false, checked = false;
  double started = 0;
  std::string error;
  bool running() const
  {
    return stage > Trajectory::Idle && stage < Trajectory::Complete && error.empty();
  }
};

class Assembly
{
public:
  explicit Assembly(const tools::Config & config);
  Command step(Event event, const Feedback & feedback, const vision::Observation & frame = {});
  const State & state() const { return state_; }
  const vision::ServoState & servo() const { return servo_.state(); }
  bool needs_frame(double now) const;

private:
  void reset(double now);
  void enter(Trajectory::Stage next, double now, Command & out);
  void fail(const std::string & message, Command & out);
  void plan();
  void track(const Feedback & f, const vision::Observation & frame, Command & out);
  void advance(const Feedback & f, bool fresh, Command & out);
  tools::Config config_;
  arm::Kinematics ik_;
  vision::VisualServo servo_;
  State state_;
  std::optional<Trajectory> plan_;
  double begin_ = 0, paused_at_ = 0;
};
}  // namespace assembly
#endif

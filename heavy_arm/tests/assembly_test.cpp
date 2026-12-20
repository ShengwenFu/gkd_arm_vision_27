#include "tasks/assembly/assembly.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "tasks/arm/joint_reference.hpp"

namespace
{
using assembly::Event;
using T = assembly::Trajectory;
using tools::Point;
const vision::Pose home{Point(0, 0.446, 0.403), 0};

void check(bool ok, const std::string & reason)
{
  if (!ok) throw std::runtime_error(reason);
}

// The C++ controller has no access to a scene. This ideal plant applies its commands
// and supplies independently controllable contact, vision and joint measurements.
struct Fixture
{
  assembly::Assembly controller;
  assembly::Feedback f;
  vision::Pose pose = home;
  bool visible = true, stalled = false;
  int ticks = 0;
  explicit Fixture(const tools::Config & cfg) : controller(cfg)
  {
    f.continuous = f.poles_ok = true;
    f.pull.fill(0.1);
    f.depth.fill(cfg.insert_depth);
    f.alignment.fill(1);
    f.lift = 0.086;
    f.actual = f.reference = arm::Kinematics(cfg).solve(home.centre + Point(0, 0, cfg.hover));
  }

  const assembly::State & state() const { return controller.state(); }
  const vision::ServoState & servo() const { return controller.servo(); }

  assembly::Command send(Event event, double age = 0)
  {
    f.now = ticks * 0.01;
    vision::Observation frame;
    if (visible) frame = {f.now - age, pose, {}};
    auto out = controller.step(event, f, frame);
    if (out.hold) f.reference = f.actual;
    if (out.target && !stalled) f.reference = f.actual = *out.target;
    if (out.grips) f.held = *out.grips;
    if (out.seat) f.seated = *out.seat;
    if (event == Event::Tick && !state().paused) ++ticks;
    return out;
  }

  assembly::Command next_frame(double age = 0)
  {
    for (int i = 0; i < 10 && !controller.needs_frame(ticks * 0.01); ++i) send(Event::Tick);
    check(controller.needs_frame(ticks * 0.01), "no camera request");
    return send(Event::Tick, age);
  }

  void until(T::Stage stage)
  {
    for (int n = 0; state().running() && state().stage != stage && n < 2000; ++n) send(Event::Tick);
    check(state().stage == stage && state().error.empty(), "stage not reached: " + state().error);
  }

  void expect_fault(const std::string & message)
  {
    assembly::Command out;
    for (int n = 0; state().running() && n < 2000; ++n) out = send(Event::Tick);
    check(
      !state().running() && state().error.find(message) != std::string::npos && out.hold &&
        !out.target && out.attract == false,
      "unexpected fault response: " + state().error);
  }
};

void test_reference()
{
  tools::Joints q = tools::Joints::Zero();
  const tools::Joints target = tools::Joints::LinSpaced(-0.04, 0.02);
  check(
    arm::advance_reference(q, target, 0.5, 0.002) && q.isApprox(target / 40),
    "unsynchronized references");
  check(!arm::advance_reference(q, target, 0.5, 0.10) && q == target, "joint overshoot");
  try {
    arm::advance_reference(q, target, 0, 0.002);
    check(false, "invalid speed accepted");
  } catch (const std::invalid_argument &) {
    check(q == target, "bad speed changed the reference");
  }
}

void test_frame_clock(const tools::Config & cfg)
{
  vision::VisualServo servo(cfg);
  const auto actual = arm::Kinematics(cfg).solve(home.centre + Point(0, 0, cfg.hover));
  servo.reset(0);
  const vision::Observation frame{0, home, {}};
  servo.update(0, frame, actual, false, false);
  servo.request_frame(0);
  check(!servo.due(0), "resume requested a second sample at the frozen timestamp");
  servo.request_frame(0.01);
  auto out = servo.update(0.01, frame, actual, false, false);
  check(
    out.stale && out.hold && !out.target && servo.state().valid_frames == 0,
    "repeated frame confirmed a target");
  for (double stamp : {0.3, std::numeric_limits<double>::quiet_NaN()}) {
    servo.reset(0.2);
    out = servo.update(0.2, {stamp, home, {}}, actual, false, false);
    check(out.stale && out.hold && !out.target, "invalid frame time accepted");
  }
}

void test_follow(const tools::Config & cfg)
{
  Fixture x(cfg);
  check(x.send(Event::Follow).hold, "enter follow");
  check(!x.next_frame().target && x.servo().valid_frames == 1, "initial confirmation");
  check(
    x.next_frame().target.has_value() && x.servo().frames == 2 && x.ticks == 6, "20 Hz updates");
  x.visible = false;
  check(x.next_frame().hold && !x.servo().estimate && !x.servo().settled, "occlusion");
  x.visible = true;
  x.pose.centre.x() += 0.01;
  check(!x.next_frame().target && x.next_frame().target.has_value(), "reacquisition");
  x.pose.centre.y() = 2;
  check(x.next_frame().hold && !x.servo().estimate, "unreachable pose");
  check(x.send(Event::Manual).hold && !x.state().tracking, "manual override");
  x.pose = home;
  x.f.continuous = false;
  check(!x.send(Event::Start).accepted, "started without continuous images");
  x.f.continuous = true;
  check(x.send(Event::Start).accepted, "retry after invalid start");
  x.next_frame();
  auto out = x.next_frame(0.1);
  check(out.hold && !x.state().error.empty() && !x.f.held, "stale exposure authorized motion");
  x.send(Event::Reset);
  check(!x.state().tracking && x.state().error.empty() && x.servo().frames == 0, "reset");
}

void test_insertion(const tools::Config & cfg)
{
  Fixture x(cfg);
  check(x.send(Event::Start).accepted, "start");
  x.f.dragging = true;
  for (int n = 0; n < 10; ++n) x.next_frame();
  check(x.state().stage == T::Approach && !x.servo().settled, "dragging allowed descent");
  x.f.dragging = false;
  x.until(T::Insert);
  const auto above = x.f.actual;
  x.pose.yaw = 0.004;
  x.next_frame();
  check(
    x.state().stage == T::Insert && x.servo().estimate.value().yaw == x.pose.yaw, "yaw correction");
  // Accumulated drift from the insertion anchor exceeds 1.3 mm even though each change is smaller.
  x.pose.yaw = 0.008;
  auto out = x.next_frame();
  check(
    x.state().stage == T::Approach && !x.state().checked && out.attract == false && out.hold &&
      out.target && out.target->isApprox(above),
    "did not retract along original guide axes");
  x.until(T::Insert);
  for (int i = 0; i < 10; ++i) x.next_frame();
  x.visible = false;
  out = x.next_frame();
  check(
    out.hold && !out.target && out.attract == false && x.servo().retract && !x.f.held,
    "lost during descent");
  x.pose.centre.x() += 0.01;
  x.visible = true;
  check(!x.next_frame().target, "did not wait for second frame");
  const auto retract = x.servo().retract.value();
  check(x.next_frame().target.value().isApprox(retract), "resumed with lateral motion in socket");
  x.until(T::Grip);
  check(x.f.held && !x.state().tracking, "grip not latched after recovery");
}

void test_sequence(const tools::Config & cfg)
{
  Fixture x(cfg);
  x.send(Event::LiftOnly);
  x.until(T::Transfer);
  check(x.state().paused && x.f.held && !x.send(Event::Tick).target, "lift-only pause");
  x.send(Event::TogglePause);
  check(!x.state().paused && !x.state().lift_only, "resume after lift");
  x.until(T::Release);
  check(x.f.seated && x.f.held, "handoff must overlap");
  x.until(T::Retract);
  check(x.f.seated && !x.f.held, "did not release at receiver");
  x.f.depth.fill(-0.01);
  double receiver = 0;
  for (int n = 0; x.state().running() && n < 300; ++n) {
    auto cmd = x.send(Event::Tick);
    if (cmd.receiver) receiver = *cmd.receiver;
  }
  check(
    x.state().stage == T::Complete && receiver == -cfg.receiver_stroke, "incomplete retraction");
}

void test_faults(const tools::Config & cfg)
{
  Fixture base(cfg);
  base.send(Event::Start);
  base.until(T::Insert);
  auto x = base;
  x.f.pull[1] = 0;
  x.expect_fault("电磁铁");
  check(!x.f.held, "partial latch");
  x = base;
  x.f.depth[0] = std::numeric_limits<double>::quiet_NaN();
  x.expect_fault("未同时插入");
  x = base;
  x.stalled = true;
  x.expect_fault("关节未到位");
  base.until(T::Grip);
  x = base;
  x.f.gaps[0] = 0.006;
  x.expect_fault("吸合偏差");
  check(!x.f.held, "lost grip remained constrained");
  x = base;
  x.f.lift = 0.04;
  x.expect_fault("未离开平台");
  base.until(T::Seat);
  x = base;
  x.f.seat.distance = 0.006;
  x.expect_fault("安装位偏差");
  check(x.f.held && !x.f.seated, "premature release");
  base.until(T::Release);
  x = base;
  x.f.seated = false;
  x.expect_fault("车端尚未固定");
  check(x.f.held, "released on failed handoff");
  base.until(T::Retract);
  x = base;
  x.expect_fault("尚未退出");
  x = base;
  x.f.seated = false;
  x.expect_fault("固定失效");
  x = base;
  x.f.depth.fill(-0.01);
  x.f.fitted.angle = 0.10;
  x.expect_fault("装配后检查");
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    check(argc == 2, "missing config");
    const auto cfg = tools::load(argv[1]);
    test_reference();
    test_frame_clock(cfg);
    test_follow(cfg);
    test_insertion(cfg);
    test_sequence(cfg);
    test_faults(cfg);
    std::cout << "Standalone visual servo, full assembly, recovery and interlocks passed.\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

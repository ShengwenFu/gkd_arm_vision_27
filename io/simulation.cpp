#include "simulation.h"

#include <algorithm>
#include <stdexcept>

#include "tasks/arm/joint_reference.hpp"
#include "tasks/controller.hpp"

struct HeavyContext
{
  tools::Config config;
  heavy::Controller controller;
  // Independent preview requests must not overwrite the active assembly's plan.
  arm::Kinematics ik;
  std::optional<assembly::Trajectory> trajectory;
  explicit HeavyContext(const tools::Config & c) : config(c), controller(c), ik(c) {}
};

namespace
{
using Transform = Eigen::Matrix<double, 4, 4, Eigen::RowMajor>;
thread_local std::string last_error;

vision::Tags decode(const HeavyContext * ctx, const HeavyTag * tags)
{
  vision::Tags input;
  for (int i = 0; i < 2; ++i) {
    if (tags[i].id != ctx->config.ids[i]) continue;
    auto & tag = input[i].emplace();
    tag.camera_tag = Transform(tags[i].camera_tag);
    std::copy_n(tags[i].pixels, 8, tag.pixels.data());
    tag.rms = tags[i].rms;
  }
  return input;
}

template <typename Function>
int guarded(Function fn)
{
  try {
    fn();
    return 0;
  } catch (const std::exception & e) {
    last_error = e.what();
  } catch (...) {
    last_error = "C++ 计算失败";
  }
  return -1;
}
}  // namespace

const char * heavy_error() { return last_error.c_str(); }
HeavyContext * heavy_create(const char * path, const char * scene_yaml)
{
  HeavyContext * ctx = nullptr;
  guarded([&] {
    if (!path) throw std::invalid_argument("没有配置路径");
    ctx = new HeavyContext(tools::load(path, scene_yaml ? scene_yaml : ""));
  });
  return ctx;
}
void heavy_delete(HeavyContext * ctx) { delete ctx; }

int heavy_detect(HeavyContext * ctx, const unsigned char * rgb, size_t bytes, HeavyTag * tags)
{
  return guarded([&] {
    if (!ctx || !rgb || !tags) throw std::invalid_argument("图像输入无效");
    const auto size = ctx->config.resolution;
    if (bytes != size_t(size.width) * size.height * 3) throw std::invalid_argument("图像长度无效");
    const cv::Mat img(size, CV_8UC3, const_cast<unsigned char *>(rgb));
    auto found = ctx->controller.detect_rgb(img);
    for (int i = 0; i < 2; ++i) {
      tags[i].id = -1;
      if (!found[i]) continue;
      tags[i].id = ctx->config.ids[i];
      Eigen::Map<Transform> transform(tags[i].camera_tag);
      transform = found[i]->camera_tag;
      std::copy_n(found[i]->pixels.data(), 8, tags[i].pixels);
      tags[i].rms = found[i]->rms;
    }
  });
}

int heavy_locate(
  HeavyContext * ctx, const HeavyTag * tags, const double * camera_in_base, double * pose)
{
  return guarded([&] {
    if (!ctx || !tags || !camera_in_base || !pose) throw std::invalid_argument("标记输入无效");
    auto result = ctx->controller.locate(decode(ctx, tags), Transform(camera_in_base));
    std::copy_n(result.centre.data(), 3, pose);
    pose[3] = result.yaw;
  });
}

int heavy_ik(HeavyContext * ctx, const double * centre, double yaw, double pitch, double * joints)
{
  return guarded([&] {
    if (!ctx || !centre || !joints) throw std::invalid_argument("逆解输入无效");
    const auto result = ctx->ik.solve(tools::Point(centre), yaw, pitch);
    std::copy_n(result.data(), 8, joints);
  });
}

double heavy_hover(const HeavyContext * ctx) { return ctx ? ctx->config.hover : 0; }

int heavy_plan(HeavyContext * ctx, const double * pickup, double * durations)
{
  return guarded([&] {
    if (!ctx || !pickup || !durations) throw std::invalid_argument("轨迹输入无效");
    ctx->trajectory.reset();
    assembly::Trajectory plan(ctx->config, {tools::Point(pickup), pickup[3]});
    plan.validate(ctx->ik);
    ctx->trajectory = plan;
    std::copy(plan.durations.begin(), plan.durations.end(), durations);
  });
}

int heavy_sample(HeavyContext * ctx, int stage, double u, const double * live, double * joints)
{
  return guarded([&] {
    if (!ctx || !ctx->trajectory || !live || !joints) throw std::invalid_argument("未生成有效轨迹");
    const auto q = ctx->trajectory->sample(ctx->ik, stage, u, {tools::Point(live), live[3]});
    std::copy_n(q.data(), 8, joints);
  });
}

namespace
{
int action(const std::optional<bool> & value) { return value ? static_cast<int>(*value) : -1; }

assembly::Feedback feedback(const HeavyInput & in)
{
  assembly::Feedback f;
  f.now = in.now;
  f.dragging = in.dragging;
  f.continuous = in.continuous;
  f.poles_ok = in.poles_ok;
  f.held = in.held;
  f.seated = in.seated;
  f.actual = tools::Joints(in.actual);
  f.reference = tools::Joints(in.reference);
  std::copy_n(in.depth, 2, f.depth.begin());
  std::copy_n(in.radial, 2, f.radial.begin());
  std::copy_n(in.alignment, 2, f.alignment.begin());
  std::copy_n(in.gaps, 2, f.gaps.begin());
  std::copy_n(in.pull, 2, f.pull.begin());
  f.lift = in.lift;
  f.seat = {in.seat_error[0], in.seat_error[1]};
  f.fitted = {in.fitted_error[0], in.fitted_error[1]};
  return f;
}

void write_result(
  const heavy::Controller & controller, const assembly::Command & cmd, HeavyOutput & out)
{
  const auto & state = controller.state();
  const auto & servo = controller.servo();
  out = {};
  out.accepted = cmd.accepted;
  out.entered = cmd.entered;
  out.stage = state.stage;
  out.running = state.running();
  out.tracking = state.tracking;
  out.paused = state.paused;
  out.lift_only = state.lift_only;
  out.checked = state.checked;
  out.started = state.started;
  out.next_sample = servo.next_sample;
  out.frames = servo.frames;
  out.valid_frames = servo.valid_frames;
  out.settled = servo.settled;
  out.retracting = servo.retract.has_value();
  out.has_estimate = servo.estimate.has_value();
  if (servo.estimate) {
    std::copy_n(servo.estimate->centre.data(), 3, out.estimate);
    out.estimate[3] = servo.estimate->yaw;
  }
  out.hold = cmd.hold;
  out.move = cmd.target.has_value();
  if (cmd.target) std::copy_n(cmd.target->data(), 8, out.target);
  out.attract = action(cmd.attract);
  out.grips = action(cmd.grips);
  out.seat = action(cmd.seat);
  out.set_receiver = cmd.receiver.has_value();
  out.receiver = cmd.receiver.value_or(0);
  out.error = state.error.c_str();
  out.warning = servo.warning.c_str();
}
}  // namespace

int heavy_control(
  HeavyContext * ctx, const HeavyInput * in, HeavyOutput * out, size_t input_size,
  size_t output_size)
{
  return guarded([&] {
    if (
      !ctx || !in || !out || input_size != sizeof(HeavyInput) || output_size != sizeof(HeavyOutput))
      throw std::invalid_argument("控制接口不匹配，请重新编译 heavy_sim");
    using Event = assembly::Event;
    if (in->event < 0 || in->event > static_cast<int>(Event::TogglePause))
      throw std::invalid_argument("控制事件无效");
    const auto event = static_cast<Event>(in->event);
    std::optional<heavy::Frame> frame;
    if (ctx->controller.needs_frame(event, in->now)) {
      frame = heavy::Frame{in->frame_time, decode(ctx, in->tags), Transform(in->camera_in_base)};
    }
    const auto cmd = ctx->controller.update(event, feedback(*in), frame);
    write_result(ctx->controller, cmd, *out);
  });
}

int heavy_advance_reference(double * reference, const double * target, double max_speed, double dt)
{
  bool moving = false;
  const int rc = guarded([&] {
    if (!reference || !target) throw std::invalid_argument("关节输入无效");
    tools::Joints current(reference);
    moving = arm::advance_reference(current, tools::Joints(target), max_speed, dt);
    std::copy_n(current.data(), 8, reference);
  });
  return rc < 0 ? rc : static_cast<int>(moving);
}

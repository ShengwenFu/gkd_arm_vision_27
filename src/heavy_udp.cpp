#include <fmt/format.h>

#include <chrono>
#include <csignal>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "io/arm_udp.hpp"
#include "tasks/controller.hpp"

namespace
{
using assembly::Event;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

// Follow only. The full MuJoCo assembly sequence requires additional contact measurements.
void follow(const tools::Config & cfg, io::ArmUdp & udp, cv::VideoCapture & camera, cv::Mat bgr)
{
  heavy::Controller controller(cfg);
  assembly::Feedback feedback;
  controller.update(Event::Follow, feedback);
  const auto start = Clock::now();
  const bool live = camera.isOpened();
  std::string previous;
  const auto report = [&previous](const std::string & status) {
    if (status != previous) fmt::print(stderr, "{}\n", status);
    previous = status;
  };
  cv::Mat rgb;
  while (running) {
    if (live) {
      if (!camera.read(bgr)) throw std::runtime_error("相机读取失败");
    } else {
      // The image option simulates repeated exposures of a stationary scene on a test bench.
      std::this_thread::sleep_until(
        start + std::chrono::duration<double>(controller.servo().next_sample));
    }
    if (bgr.size() != cfg.resolution || bgr.type() != CV_8UC3)
      throw std::runtime_error("相机格式或分辨率与标定不匹配");
    feedback.now = std::chrono::duration<double>(Clock::now() - start).count();
    if (!controller.needs_frame(Event::Tick, feedback.now)) continue;
    const auto actual = udp.receive();
    if (!actual) {
      // Never treat a missing measurement as eight zeros or reuse an old joint packet.
      report("等待电控关节角");
      controller.update(Event::Follow, feedback);
      if (!live) std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    feedback.actual = *actual;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    const auto cmd = controller.update(Event::Tick, feedback, heavy::Frame{feedback.now, rgb});
    if (running && cmd.accepted && !cmd.hold && cmd.target) {
      udp.send(*cmd.target);
      report("跟随中，正在发送八个目标关节角");
    } else if (!controller.state().error.empty()) {
      report(controller.state().error);
    } else if (!controller.servo().warning.empty()) {
      report(controller.servo().warning);
    }
  }
}
}  // namespace

int main(int argc, char * argv[])
{
  if (argc != 4 || (std::string(argv[2]) != "--image" && std::string(argv[2]) != "--camera")) {
    fmt::print("用法 heavy_udp <配置.yaml> (--image <测试图> | --camera <设备序号>)\n");
    return argc == 2 && std::string(argv[1]) == "--help" ? 0 : 1;
  }
  try {
    const bool live = std::string(argv[2]) == "--camera";
    const auto cfg = live ? tools::load_real(argv[1]) : tools::load(argv[1]);
    cv::VideoCapture camera;
    cv::Mat bgr;
    if (!live) {
      bgr = cv::imread(argv[3], cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
      if (bgr.empty()) throw std::runtime_error("无法读取测试图");
      fmt::print(stderr, "静态图联调模式，将按同一张图片计算并发送目标角。\n");
    } else {
      const std::string id(argv[3]);
      size_t used = 0;
      const int index = std::stoi(id, &used);
      if (index < 0 || used != id.size()) throw std::invalid_argument("相机序号无效");
      if (!camera.open(index)) throw std::runtime_error("无法打开 OpenCV 相机");
      camera.set(cv::CAP_PROP_FRAME_WIDTH, cfg.resolution.width);
      camera.set(cv::CAP_PROP_FRAME_HEIGHT, cfg.resolution.height);
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    io::ArmUdp udp(argv[1]);
    fmt::print(stderr, "UDP 视觉跟随已启动，配置文件 {}。按 Ctrl+C 退出。\n", argv[1]);
    follow(cfg, udp, camera, bgr);
    return 0;
  } catch (const std::exception & e) {
    fmt::print(stderr, "{}\n", e.what());
    return 1;
  }
}

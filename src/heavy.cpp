#include <fmt/format.h>
#include <fmt/ranges.h>

#include <opencv2/core/utility.hpp>

#include "io/camera.hpp"
#include "tasks/assembly/trajectory.hpp"
#include "tasks/vision/pose_solver.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明 }"
  "{real | | 使用实机标定，默认回放 MuJoCo 图像 }"
  "{@config-path | configs/gkdheavy.yaml | YAML 配置路径 }"
  "{@input | | 原始相机图片或视频 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help") || argc < 3) {
    cli.printMessage();
    return cli.has("help") ? 0 : 1;
  }
  try {
    const auto path = cli.get<std::string>(0);
    const auto config = cli.has("real") ? tools::load_real(path) : tools::load(path);
    io::Camera camera(cli.get<std::string>(1));
    vision::MarkerDetector detector(config);
    vision::PoseSolver solver(config);
    arm::Kinematics ik(config);
    cv::Mat img;
    double timestamp;
    int frame = 0, accepted = 0;
    fmt::print(
      "frame,time_s,x_m,y_m,z_m,yaw_rad,hover_L1,hover_L2,hover_L3,hover_L4,hover_R1,hover_R2,"
      "hover_R3,hover_R4\n");
    while (camera.read(img, timestamp)) {
      ++frame;
      try {
        const auto pose = solver.solve(detector.detect(img), config.camera_in_base);
        assembly::Trajectory(config, pose).validate(ik);
        const auto q = ik.solve(pose.centre + config.hover * tools::Point::UnitZ(), pose.yaw);
        fmt::print(
          "{},{:.6f},{:.9f},{:.9f},{:.9f}\n", frame, timestamp,
          fmt::join(pose.centre.data(), pose.centre.data() + 3, ","), pose.yaw,
          fmt::join(q.data(), q.data() + 8, ","));
        ++accepted;
      } catch (const std::domain_error & e) {
        fmt::print(stderr, "第 {} 帧跳过，{}\n", frame, e.what());
      }
    }
    fmt::print(stderr, "有效帧 {}/{}\n", accepted, frame);
    return accepted ? 0 : 2;
  } catch (const std::exception & e) {
    fmt::print(stderr, "{}\n", e.what());
    return 1;
  }
}

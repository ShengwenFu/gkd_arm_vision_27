#include <cmath>
#include <iostream>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

#include "tasks/assembly/trajectory.hpp"

namespace
{
using tools::Point;
void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

template <typename Fn>
void reject(Fn fn, const char * message)
{
  try {
    fn();
  } catch (const std::logic_error &) {
    return;
  }
  throw std::runtime_error(message);
}

// Synthesize raw pixels with a nonzero lens distortion, independently of the solver.
vision::Tags project(const tools::Config & cfg, const vision::Pose & pose)
{
  const Eigen::AngleAxisd rz(pose.yaw, Point::UnitZ());
  const Eigen::Matrix4d eye = cfg.camera_in_base.inverse();
  const Eigen::Matrix3d r = eye.topLeftCorner<3, 3>() * rz.toRotationMatrix();
  const double h = cfg.side * 0.5;
  const std::vector<cv::Point3d> points = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  vision::Tags tags;
  for (int i = 0; i < 2; ++i) {
    auto & t = tags[i].emplace();
    const Point p =
      eye.topLeftCorner<3, 3>() * (pose.centre + rz * cfg.markers[i]) + eye.topRightCorner<3, 1>();
    t.camera_tag.topLeftCorner<3, 3>() = r;
    t.camera_tag.topRightCorner<3, 1>() = p;
    const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> rows = r;
    std::vector<cv::Point2d> pixels;
    cv::projectPoints(
      points, cv::Matx33d(rows.data()), cv::Vec3d(p.data()), cfg.camera_matrix, cfg.distort_coeffs,
      pixels);
    for (int j = 0; j < 4; ++j) t.pixels.row(j) << pixels[j].x, pixels[j].y;
    t.rms = 0;
    t.camera_tag(0, 3) += 0.0003;
  }
  return tags;
}

void test_vision(tools::Config cfg)
{
  cfg.distort_coeffs = {-0.16, 0.02, 0.001, -0.002, 0.01};
  vision::PoseSolver solver(cfg);
  const vision::Pose target{Point(0.047, 0.438, 0.403), 0.13};
  auto tags = project(cfg, target);
  const auto solve = [&] { return solver.solve(tags, cfg.camera_in_base); };
  auto pose = solve();
  check(
    (pose.centre - target.centre).norm() < 1e-7 && std::abs(pose.yaw - target.yaw) < 1e-7,
    "distorted corner fit");
  tags[0]->rms = std::numeric_limits<double>::quiet_NaN();
  reject(solve, "non-finite RMS accepted");
  tags[0]->rms = 0;
  tags[1]->pixels(1, 0) += 12;
  reject(solve, "inconsistent corners accepted");
  tags[1].reset();
  reject(solve, "single marker accepted");
  vision::MarkerDetector detector(cfg);
  auto blank = detector.detect(cv::Mat::zeros(cfg.resolution, CV_8UC3));
  check(!blank[0] && !blank[1], "blank frame");
  reject([&] { detector.detect(cv::Mat::zeros(10, 20, CV_8UC3)); }, "resized input accepted");
  auto bad = cfg.camera_in_base;
  bad.col(0) *= -1;
  reject([&] { tools::check_transform(bad); }, "reflected frame accepted");
}

void test_motion(const tools::Config & cfg)
{
  arm::Kinematics ik(cfg);
  const vision::Pose target{Point(0.013, 0.438, 0.403), -0.07};
  const auto q = ik.solve(target.centre, target.yaw);
  const Eigen::AngleAxisd yaw(target.yaw, Point::UnitZ());
  for (int i = 0; i < 2; ++i) {
    const auto & a = cfg.arms[i];
    const auto angles = q.segment<4>(4 * i);
    Eigen::Matrix3d r = Eigen::AngleAxisd(angles[0], Point::UnitZ()).toRotationMatrix();
    Point tip = a.shoulder;
    int j = 1;
    for (const auto & link : {a.upper, a.fore, a.tool}) {
      r *= Eigen::AngleAxisd(angles[j++], Point::UnitX()).toRotationMatrix();
      tip += r * link;
    }
    check(tip.isApprox(target.centre + yaw * cfg.grips[i], 1e-10), "forward kinematics mismatch");
  }
  assembly::Trajectory plan(cfg, target);
  plan.validate(ik);
  for (int stage = 2; stage < 8; ++stage)
    check(
      plan.sample(ik, stage, 1, target).isApprox(plan.sample(ik, stage + 1, 0, target), 1e-10),
      "trajectory discontinuity");
  reject([&] { plan.sample(ik, 2, 1.1, target); }, "invalid phase accepted");
  reject([&] { ik.solve(Point(0, 2, 1)); }, "out of reach");
  auto narrow = cfg;
  narrow.upper[0] = narrow.lower[0] + 0.01;
  reject([&] { arm::Kinematics(narrow).solve(target.centre, target.yaw); }, "joint limits ignored");
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    check(argc == 2, "missing config");
    const auto cfg = tools::load(argv[1]);
    test_vision(cfg);
    test_motion(cfg);
    std::cout << "Vision, rejection, kinematics and path continuity passed.\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

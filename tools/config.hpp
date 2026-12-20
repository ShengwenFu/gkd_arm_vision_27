#ifndef TOOLS__CONFIG_HPP
#define TOOLS__CONFIG_HPP

#include <Eigen/Geometry>
#include <array>
#include <opencv2/core.hpp>
#include <string>

namespace tools
{
using Point = Eigen::Vector3d;
using Joints = Eigen::Matrix<double, 8, 1>;
struct Arm
{
  Point shoulder, upper, fore, tool;
};

// Column vectors, metres and radians. Camera axes are right/down/forward.
struct Config
{
  cv::Size resolution;
  cv::Matx33d camera_matrix;
  cv::Vec<double, 5> distort_coeffs;
  Eigen::Matrix4d camera_in_base;
  std::array<int, 2> ids;
  double side, max_reprojection_px, max_pair_error_m, hover;
  std::array<Point, 2> markers, grips;
  std::array<Arm, 2> arms;
  Point dock;
  double pitch, insert_depth, receiver_stroke;
  Joints lower, upper;
};

// Replay uses the MuJoCo snapshot. A running simulation supplies its own flat scene data.
Config load(const std::string & config_path, const std::string & scene_yaml = {});
// Physical cameras use only the measured top-level calibration.
Config load_real(const std::string & config_path);
void check_transform(const Eigen::Matrix4d & transform);
}  // namespace tools
#endif

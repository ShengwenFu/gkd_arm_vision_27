#include "config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace tools
{
namespace
{
template <int N>
Eigen::Matrix<double, N, 1> values(const YAML::Node & yaml, const std::string & key)
{
  auto data = yaml[key].as<std::array<double, N>>();
  Eigen::Matrix<double, N, 1> result(data.data());
  if (!result.allFinite()) throw std::invalid_argument("非有限参数 " + key);
  return result;
}

double positive(const YAML::Node & yaml, const std::string & key)
{
  double v = yaml[key].as<double>();
  if (!std::isfinite(v) || v <= 0) throw std::invalid_argument("需要正数 " + key);
  return v;
}
}  // namespace

void check_transform(const Eigen::Matrix4d & t)
{
  auto r = t.topLeftCorner<3, 3>();
  if (
    !t.allFinite() || !t.row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-8) ||
    !(r.transpose() * r).isIdentity(1e-6) || std::abs(r.determinant() - 1) > 1e-6)
    throw std::invalid_argument("相机外参需要刚体变换");
}

Config load(const std::string & config_path, const std::string & scene_yaml)
{
  const auto yaml = YAML::LoadFile(config_path);
  const auto file =
    std::filesystem::path(config_path).parent_path() / yaml["calibration"].as<std::string>();
  const auto c = scene_yaml.empty() ? YAML::LoadFile(file.string()) : YAML::Load(scene_yaml);
  Config cfg;
  cfg.max_reprojection_px = positive(yaml, "max_reprojection_px");
  cfg.max_pair_error_m = positive(yaml, "max_pair_error_m");
  cfg.hover = positive(yaml, "hover_m");
  cfg.resolution = {c["width"].as<int>(), c["height"].as<int>()};
  cfg.camera_matrix = cv::Matx33d(values<9>(c, "camera_matrix").data());
  cfg.distort_coeffs = cv::Vec<double, 5>(values<5>(c, "distort_coeffs").data());
  auto & k = cfg.camera_matrix;
  if (
    cfg.resolution.empty() || k(0, 0) <= 0 || k(1, 1) <= 0 || k(0, 1) != 0 || k(1, 0) != 0 ||
    k(2, 0) != 0 || k(2, 1) != 0 || k(2, 2) != 1)
    throw std::invalid_argument("相机内参无效");
  cfg.camera_in_base =
    Eigen::Matrix<double, 4, 4, Eigen::RowMajor>(values<16>(c, "T_base_camera").data());
  check_transform(cfg.camera_in_base);
  cfg.ids = c["marker_ids"].as<std::array<int, 2>>();
  cfg.side = positive(c, "marker_side_m");
  if (cfg.ids[0] == cfg.ids[1]) throw std::invalid_argument("双标记 ID 重复");
  for (int i = 0; i < 2; ++i) {
    const std::string prefix = i == 0 ? "left_" : "right_";
    if (cfg.ids[i] < 0 || cfg.ids[i] >= 50) throw std::invalid_argument("标记不属于 DICT_4X4_50");
    cfg.markers[i] = values<3>(c, prefix + "marker_m");
    cfg.grips[i] = values<3>(c, prefix + "grip_m");
    auto & arm = cfg.arms[i];
    arm = {
      values<3>(c, prefix + "shoulder_m"), values<3>(c, prefix + "upper_m"),
      values<3>(c, prefix + "fore_m"), values<3>(c, prefix + "tool_m")};
    if (arm.upper.tail<2>().norm() < 1e-6 || arm.fore.tail<2>().norm() < 1e-6)
      throw std::invalid_argument("连杆长度无效");
  }
  const Point delta = cfg.markers[1] - cfg.markers[0];
  if (delta.x() <= cfg.side || delta.tail<2>().norm() > 1e-8)
    throw std::invalid_argument("双标记应沿横板 X 轴排列");
  cfg.dock = values<3>(c, "dock_m");
  cfg.pitch = c["dock_pitch_rad"].as<double>();
  cfg.insert_depth = positive(c, "insert_depth_m");
  cfg.receiver_stroke = positive(c, "receiver_stroke_m");
  if (!std::isfinite(cfg.pitch)) throw std::invalid_argument("安装座倾角无效");
  cfg.lower = values<8>(c, "joint_lower_rad");
  cfg.upper = values<8>(c, "joint_upper_rad");
  if ((cfg.lower.array() >= cfg.upper.array()).any()) throw std::invalid_argument("关节限位无效");
  return cfg;
}
}  // namespace tools

#include "pose_solver.hpp"

#include <Eigen/QR>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

namespace vision
{
using tools::Point;
namespace
{
Eigen::Matrix3d rotation(double yaw)
{
  return Eigen::AngleAxisd(yaw, Point::UnitZ()).toRotationMatrix();
}
}  // namespace

PoseSolver::PoseSolver(const tools::Config & config) : config_(config)
{
  const double h = config.side / 2;
  const std::array<Point, 4> offsets = {
    Point(-h, h, 0), Point(h, h, 0), Point(h, -h, 0), Point(-h, -h, 0)};
  for (int i = 0; i < 8; ++i) corners_[i] = config.markers[i / 4] + offsets[i % 4];
}

Pose PoseSolver::solve(const Tags & tags, const Eigen::Matrix4d & camera_in_base) const
{
  tools::check_transform(camera_in_base);
  std::array<Point, 2> centres;
  std::vector<cv::Point2d> pixels;
  for (int i = 0; i < 2; ++i) {
    if (!tags[i]) throw std::domain_error("需要同时看到两个标记");
    const Tag & tag = *tags[i];
    if (!(tag.rms >= 0 && tag.rms <= config_.max_reprojection_px))
      throw std::domain_error("标记重投影误差过大");
    if (!tag.camera_tag.allFinite() || tag.camera_tag(2, 3) <= 0 || !tag.pixels.allFinite())
      throw std::domain_error("标记位姿或角点无效");
    centres[i] = (camera_in_base * tag.camera_tag).topRightCorner<3, 1>();
    for (int j = 0; j < 4; ++j) pixels.emplace_back(tag.pixels(j, 0), tag.pixels(j, 1));
  }
  const auto & m = config_.markers;
  const Point delta = centres[1] - centres[0];
  if (
    std::abs(delta.z()) > config_.max_pair_error_m ||
    std::abs(delta.norm() - (m[1] - m[0]).norm()) > config_.max_pair_error_m)
    throw std::domain_error("双标记间距或高度不一致");
  double yaw = std::atan2(delta.y(), delta.x());
  Point centre = (centres[0] + centres[1] - rotation(yaw) * (m[0] + m[1])) / 2;

  // Raw image points remain available for the overlay. The joint fit uses pinhole pixels.
  const auto & k = config_.camera_matrix;
  std::vector<cv::Point2d> rectified;
  cv::undistortPoints(pixels, rectified, k, config_.distort_coeffs, cv::noArray(), k);
  const Eigen::Matrix3d projection = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(k.val) *
                                     camera_in_base.topLeftCorner<3, 3>().transpose();
  const Point eye = camera_in_base.topRightCorner<3, 1>();
  // Level carrier: solve jointly for XYZ and yaw using both squares, never roll or pitch.
  Eigen::Matrix<double, 16, 4> jacobian;
  Eigen::Matrix<double, 16, 1> residual;
  for (int step = 0; step <= 4; ++step) {
    const auto r = rotation(yaw);
    for (int i = 0; i < 8; ++i) {
      const Point offset = r * corners_[i];
      const Point h = projection * (centre + offset - eye);
      if (!(h.z() > 0)) throw std::domain_error("标记不在相机前方");
      const Eigen::Vector2d xy = h.head<2>() / h.z();
      residual.segment<2>(2 * i) = Eigen::Vector2d(rectified[i].x, rectified[i].y) - xy;
      const Eigen::Matrix<double, 2, 3> j =
        (projection.topRows<2>() - xy * projection.row(2)) / h.z();
      jacobian.block<2, 3>(2 * i, 0) = j;
      jacobian.block<2, 1>(2 * i, 3) = j.col(1) * offset.x() - j.col(0) * offset.y();
    }
    if (!residual.allFinite() || !jacobian.allFinite()) throw std::domain_error("角点无效");
    if (step == 4) break;
    const auto qr = jacobian.colPivHouseholderQr();
    if (qr.rank() != 4) throw std::domain_error("标记几何退化");
    const Eigen::Vector4d change = qr.solve(residual);
    if (change.norm() < 1e-10) break;
    centre += change.head<3>();
    yaw += change[3];
  }
  if (residual.norm() / std::sqrt(8.0) > config_.max_reprojection_px)
    throw std::domain_error("两个标记的角点不一致");
  return {centre, yaw};
}
}  // namespace vision

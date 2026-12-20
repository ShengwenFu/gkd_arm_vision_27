#ifndef TASKS__VISION__MARKER_DETECTOR_HPP
#define TASKS__VISION__MARKER_DETECTOR_HPP

#include <opencv2/objdetect/aruco_detector.hpp>
#include <optional>
#include <vector>

#include "tools/config.hpp"

namespace vision
{
struct Tag
{
  Eigen::Matrix4d camera_tag = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 4, 2, Eigen::RowMajor> pixels;
  double rms;
};
using Tags = std::array<std::optional<Tag>, 2>;

class MarkerDetector
{
public:
  explicit MarkerDetector(const tools::Config & config);
  Tags detect(const cv::Mat & image, bool rgb = false) const;

private:
  tools::Config config_;
  cv::aruco::ArucoDetector detector_;
  std::vector<cv::Point3d> points_;
};
}  // namespace vision
#endif

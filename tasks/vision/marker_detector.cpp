#include "marker_detector.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace vision
{
MarkerDetector::MarkerDetector(const tools::Config & config) : config_(config)
{
  cv::aruco::DetectorParameters params;
  params.cornerRefinementMethod = cv::aruco::CORNER_REFINE_APRILTAG;
  detector_.setDictionary(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
  detector_.setDetectorParameters(params);
  const double h = config.side / 2;
  points_ = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
}

Tags MarkerDetector::detect(const cv::Mat & image, bool rgb) const
{
  if (image.size() != config_.resolution || image.type() != CV_8UC3)
    throw std::invalid_argument("相机图像格式或分辨率不匹配");
  cv::Mat gray;
  cv::cvtColor(image, gray, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  detector_.detectMarkers(gray, corners, ids);
  Tags tags;
  const auto & k = config_.camera_matrix;
  const auto & d = config_.distort_coeffs;
  for (int i = 0; i < 2; ++i) {
    auto it = std::find(ids.begin(), ids.end(), config_.ids[i]);
    // Repeated IDs make the correspondence ambiguous. Treat the tag as missing.
    if (it == ids.end() || std::find(it + 1, ids.end(), *it) != ids.end()) continue;
    auto & raw = corners[it - ids.begin()];
    std::vector<cv::Point2d> pixels(raw.begin(), raw.end());
    cv::Vec3d r, t;
    if (!cv::solvePnP(points_, pixels, k, d, r, t, false, cv::SOLVEPNP_IPPE_SQUARE)) continue;
    cv::solvePnPRefineLM(points_, pixels, k, d, r, t);
    if (!(t[2] > 0) || !cv::checkRange(r) || !cv::checkRange(t)) continue;
    cv::Matx33d rotation;
    cv::Rodrigues(r, rotation);
    std::vector<cv::Point2d> projected;
    cv::projectPoints(points_, r, t, k, d, projected);
    Tag tag;
    tag.camera_tag.topLeftCorner<3, 3>() =
      Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(rotation.val);
    tag.camera_tag.topRightCorner<3, 1>() = tools::Point(t.val);
    double sum = 0;
    for (int j = 0; j < 4; ++j) {
      tag.pixels.row(j) << pixels[j].x, pixels[j].y;
      const auto err = projected[j] - pixels[j];
      sum += err.dot(err);
    }
    tag.rms = std::sqrt(sum / 4);
    tags[i] = tag;
  }
  return tags;
}
}  // namespace vision

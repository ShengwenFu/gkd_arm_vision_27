#include "camera.hpp"

#include <filesystem>
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>

namespace io
{
Camera::Camera(const std::string & path)
{
  if (!std::filesystem::is_regular_file(path)) throw std::runtime_error("找不到回放文件 " + path);
  if (cv::haveImageReader(path)) {
    still_ = cv::imread(path, cv::IMREAD_COLOR | cv::IMREAD_IGNORE_ORIENTATION);
    if (!still_.empty()) return;
  } else if (video_.open(path))
    return;
  throw std::runtime_error("无法读取回放文件 " + path);
}

bool Camera::read(cv::Mat & bgr, double & time_s)
{
  if (!still_.empty()) {
    bgr = std::move(still_);
    time_s = 0;
    return true;
  }
  if (!video_.isOpened() || !video_.read(bgr)) return false;
  time_s = video_.get(cv::CAP_PROP_POS_MSEC) * 0.001;
  return true;
}
}  // namespace io

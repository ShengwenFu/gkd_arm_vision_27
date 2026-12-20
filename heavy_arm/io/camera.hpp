#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <opencv2/videoio.hpp>
#include <string>

namespace io
{
// Offline image/video source. Time is relative to the beginning of the recording.
class Camera
{
public:
  explicit Camera(const std::string & path);
  bool read(cv::Mat & bgr, double & time_s);

private:
  cv::Mat still_;
  cv::VideoCapture video_;
};
}  // namespace io
#endif

#include "tools/config.hpp"

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace
{
struct TempConfig
{
  std::string path = "camera_test_" + std::to_string(::getpid()) + ".yaml";
  void save(const YAML::Node & data) const
  {
    std::ofstream out(path);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out << data << '\n';
  }
  ~TempConfig() { std::remove(path.c_str()); }
};

void test_profiles(const std::string & path)
{
  TempConfig file;
  auto yaml = YAML::LoadFile(path);
  const auto snapshot = tools::load(path);
  // Synthetic device calibration deliberately differs from both the reference and the snapshot.
  yaml["width"] = 800;
  yaml["height"] = 600;
  yaml["camera_matrix"] = YAML::Load("[620,0,399, 0,621,299, 0,0,1]");
  yaml["distort_coeffs"] = YAML::Load("[-0.1,0.01,0,0,0]");
  yaml["T_base_camera"] = YAML::Load("[1,0,0,0.1, 0,1,0,0.2, 0,0,1,0.3, 0,0,0,1]");
  file.save(yaml);
  const auto device = tools::load_real(file.path);
  const auto replay = tools::load(file.path);
  if (
    device.resolution != cv::Size(800, 600) || device.camera_matrix(0, 0) != 620 ||
    device.distort_coeffs[0] != -0.1 || device.camera_in_base(2, 3) != 0.3)
    throw std::runtime_error("real camera calibration ignored");
  if (
    replay.resolution != snapshot.resolution || replay.camera_matrix != snapshot.camera_matrix ||
    replay.distort_coeffs != snapshot.distort_coeffs ||
    !replay.camera_in_base.isApprox(snapshot.camera_in_base) || replay.ids != device.ids)
    throw std::runtime_error("device calibration changed simulation");

  for (const std::string key : {"camera_matrix", "distort_coeffs", "T_base_camera"}) {
    auto incomplete = YAML::Clone(yaml);
    incomplete[key] = YAML::Null;
    file.save(incomplete);
    try {
      tools::load_real(file.path);
    } catch (const std::invalid_argument & error) {
      if (std::string(error.what()).find(key) != std::string::npos) continue;
      throw;
    }
    throw std::runtime_error("missing camera field accepted: " + key);
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    if (argc != 2) throw std::invalid_argument("missing config");
    test_profiles(argv[1]);
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

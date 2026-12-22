#pragma once

#include <filesystem>
#include <string>
#include <vector>
#include "preentend_perception/surface_reconstruction.hpp"

namespace preentend_perception::cloud_input
{
struct InputCloud
{
  std::vector<Point3> points;
  std::string frame;
};

InputCloud read_input(const std::filesystem::path &path);
}  // namespace preentend_perception::cloud_input

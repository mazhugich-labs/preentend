#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

namespace preentend_perception::sdf_smoothing
{
struct Settings
{
  std::string algorithm;
  int iterations;
  int kernel_width;
  std::string grid_name;
  int64_t max_active_voxels;
};

uint64_t smooth_file(const std::filesystem::path &input, const std::filesystem::path &output,
  const std::string &source_id, const Settings &settings);
}  // namespace preentend_perception::sdf_smoothing

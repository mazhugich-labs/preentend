#pragma once

#include <array>
#include <filesystem>
#include "surface_reconstruction/mesh_extraction.hpp"

namespace preentend_perception::mesh_segmentation
{
struct Settings
{
  std::array<double, 3> up;
  std::array<double, 3> robot_1_side;
  double minimum_axis_ratio;
  double plane_tolerance;
};
struct Result
{
  std::array<mesh_extraction::Mesh, 2> meshes;
  std::array<double, 3> plane_origin;
  std::array<double, 3> plane_normal;
};
mesh_extraction::Mesh read_mesh(const std::filesystem::path &path);
Result split(const mesh_extraction::Mesh &input, const Settings &settings);
}  // namespace preentend_perception::mesh_segmentation

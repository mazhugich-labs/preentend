#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace preentend_planning
{
struct Mesh
{
  std::vector<std::array<double, 3>> vertices;
  std::vector<std::array<uint32_t, 3>> triangles;
  std::string frame;
};
struct Settings
{
  std::array<double, 3> up;
  std::array<double, 3> robot_1_side;
  double minimum_axis_ratio;
  double minimum_box_extent;
};
struct Geometry
{
  std::array<double, 3> center;
  std::array<double, 4> orientation;  // Quaternion x, y, z, w.
  std::array<double, 3> size;
  std::array<double, 3> normal;
  double offset;
};
Mesh read_mesh(const std::filesystem::path &path);
Geometry fit_geometry(const Mesh &mesh, const Settings &settings);
}  // namespace preentend_planning

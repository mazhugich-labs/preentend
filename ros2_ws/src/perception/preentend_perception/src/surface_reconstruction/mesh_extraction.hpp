#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace preentend_perception::mesh_extraction
{
struct Settings
{
  double isovalue;
  double adaptivity;
  std::string grid_name;
  int64_t max_active_voxels;
};

struct Mesh
{
  std::vector<std::array<double, 3>> vertices;
  std::vector<std::array<uint32_t, 3>> triangles;
  std::string frame;
};

Mesh extract_mesh(const std::filesystem::path &input, const Settings &settings);
void write_ply(const std::filesystem::path &output, const Mesh &mesh, const std::string &source_id,
  const std::string &source_kind = "source_sdf");
}  // namespace preentend_perception::mesh_extraction

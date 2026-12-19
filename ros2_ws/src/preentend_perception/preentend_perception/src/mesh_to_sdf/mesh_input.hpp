#ifndef PREENTEND_PERCEPTION__MESH_TO_SDF__MESH_INPUT_HPP_
#define PREENTEND_PERCEPTION__MESH_TO_SDF__MESH_INPUT_HPP_

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace preentend_perception::mesh_to_sdf
{
struct MeshInput
{
  std::vector<std::array<double, 3>> vertices;
  std::vector<std::array<int32_t, 3>> triangles;
  std::string frame;
};

struct Settings
{
  double voxel_size;
  double exterior_band_width;
  double interior_band_width;
};

MeshInput read_mesh(const std::filesystem::path &path);
uint64_t write_sdf(const MeshInput &mesh, const Settings &settings,
                   const std::string &mesh_id, const std::filesystem::path &output);
}  // namespace preentend_perception::mesh_to_sdf
#endif

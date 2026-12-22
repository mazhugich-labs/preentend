#include "signed_distance.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <openvdb/openvdb.h>
#include <openvdb/io/File.h>
#include <openvdb/tools/MeshToVolume.h>
#include <rclcpp/rclcpp.hpp>

namespace preentend_perception::signed_distance
{
namespace
{
struct RosInterrupter
{
  void start(const char * = nullptr) {}
  void end() {}
  bool wasInterrupted(int = -1) const {return !rclcpp::ok();}
};
}  // namespace

uint64_t write_sdf(const MeshInput &mesh, const Settings &settings,
                   const std::string &mesh_id, const std::filesystem::path &output)
{
  openvdb::Vec3d low(mesh.vertices.front().data()), high = low;
  for (const auto &vertex : mesh.vertices) {
    for (size_t axis = 0; axis < 3; ++axis) {
      low[axis] = std::min(low[axis], vertex[axis]);
      high[axis] = std::max(high[axis], vertex[axis]);
    }
  }
  const auto origin = low * .5 + high * .5;
  std::vector<openvdb::Vec3s> vertices;
  vertices.reserve(mesh.vertices.size());
  const double margin = std::max(settings.exterior_band_width, settings.interior_band_width) + 16.;
  for (const auto &vertex : mesh.vertices) {
    openvdb::Vec3s rebased;
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto coordinate = vertex[axis] - origin[axis];
      if (!std::isfinite(coordinate) || std::abs(coordinate) > std::numeric_limits<float>::max() ||
          std::abs(coordinate) / settings.voxel_size + margin >= std::numeric_limits<int32_t>::max()) {
        throw std::invalid_argument("Mesh/voxel_size exceeds OpenVDB's coordinate range");
      }
      rebased[axis] = static_cast<float>(coordinate);
    }
    vertices.push_back(rebased);
  }
  std::vector<openvdb::Vec3I> triangles;
  triangles.reserve(mesh.triangles.size());
  for (const auto &triangle : mesh.triangles) {
    triangles.emplace_back(triangle[0], triangle[1], triangle[2]);
  }
  const auto transform = openvdb::math::Transform::createLinearTransform(settings.voxel_size);
  RosInterrupter interrupter;
  auto grid = openvdb::tools::meshToSignedDistanceField<openvdb::FloatGrid>(interrupter,
    *transform, vertices, triangles, std::vector<openvdb::Vec4I>{},
    static_cast<float>(settings.exterior_band_width), static_cast<float>(settings.interior_band_width));
  if (!rclcpp::ok()) {
    throw std::runtime_error("Mesh-to-SDF conversion interrupted by ROS shutdown");
  }
  if (!grid || grid->empty() || grid->getGridClass() != openvdb::GRID_LEVEL_SET) {
    throw std::runtime_error("OpenVDB did not produce a nonempty level set; check mesh and voxel_size");
  }
  // OpenVDB's mesh API takes float vertices. Rebase before conversion to retain
  // local detail at large world coordinates, then restore the frame transform.
  grid->transform().postTranslate(origin);
  grid->setName("sdf");
  if (!mesh.frame.empty()) {
    grid->insertMeta("frame_id", openvdb::StringMetadata(mesh.frame));
  }
  grid->insertMeta("source_mesh", openvdb::StringMetadata(mesh_id));
  grid->insertMeta("distance_units", openvdb::StringMetadata("metres"));
  grid->insertMeta("sign_convention", openvdb::StringMetadata("negative_inside"));
  grid->insertMeta("voxel_size", openvdb::DoubleMetadata(settings.voxel_size));
  grid->insertMeta("exterior_band_width", openvdb::DoubleMetadata(settings.exterior_band_width));
  grid->insertMeta("interior_band_width", openvdb::DoubleMetadata(settings.interior_band_width));
  openvdb::io::File file(output.string());
  file.write(openvdb::GridPtrVec{grid});
  file.close();
  return grid->activeVoxelCount();
}
}  // namespace preentend_perception::signed_distance

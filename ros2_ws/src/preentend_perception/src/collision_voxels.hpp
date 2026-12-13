#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>

#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include "preentend_perception/srv/collision_voxels.hpp"

namespace preentend_perception
{
// Request-local state: occupied surface cells only, without clearing sensor rays.
inline void collision_voxels(
  const srv::CollisionVoxels::Request & request, srv::CollisionVoxels::Response & response)
{
  const auto & cloud = request.cloud;
  if (!std::isfinite(request.resolution) || request.resolution <= 0 ||
    !std::isfinite(1.0 / request.resolution) || !std::isfinite(32768.0 * request.resolution) ||
    request.max_voxels == 0 ||
    request.max_voxels > 1000000 || cloud.header.frame_id.empty() ||
    uint64_t(cloud.width) * cloud.height > 2000000 ||
    uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
    uint64_t(cloud.row_step) * cloud.height != cloud.data.size())
  {throw std::invalid_argument("Invalid resolution, max_voxels [1,1000000], frame or cloud layout/size");}
  std::array<uint32_t, 3> offsets{};
  const std::array<std::string, 3> names{"x", "y", "z"};
  for (size_t axis = 0; axis < 3; ++axis) {
    size_t matches = 0;
    for (const auto & field : cloud.fields) {
      if (field.name != names[axis]) {continue;}
      ++matches;
      if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1 ||
        uint64_t(field.offset) + 4 > cloud.point_step)
      {throw std::invalid_argument("XYZ fields must be scalar FLOAT32");}
      offsets[axis] = field.offset;
    }
    if (matches != 1) {throw std::invalid_argument("Missing or duplicate XYZ field");}
  }
  octomap::OcTree tree(request.resolution);
  octomap::KeySet occupied;
  for (uint32_t row = 0; row < cloud.height; ++row) {
    for (uint32_t col = 0; col < cloud.width; ++col) {
      const auto * point = cloud.data.data() + size_t(row) * cloud.row_step +
        size_t(col) * cloud.point_step;
      std::array<float, 3> xyz{};
      for (size_t axis = 0; axis < 3; ++axis) {
        uint32_t bits = 0;
        for (unsigned byte = 0; byte < 4; ++byte) {
          bits |= uint32_t(point[offsets[axis] + byte]) <<
            (8 * (cloud.is_bigendian ? 3 - byte : byte));
        }
        std::memcpy(&xyz[axis], &bits, sizeof(float));
      }
      if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
        continue;
      }
      octomap::OcTreeKey key;
      const double bound = 32768.0 * request.resolution;
      if (xyz[0] < -bound || xyz[0] >= bound || xyz[1] < -bound || xyz[1] >= bound ||
        xyz[2] < -bound || xyz[2] >= bound ||
        !tree.coordToKeyChecked(xyz[0], xyz[1], xyz[2], key))
      {
        throw std::invalid_argument("Point outside OctoMap coordinate range for this resolution");
      }
      occupied.insert(key);
      if (occupied.size() > request.max_voxels) {
        throw std::invalid_argument("Occupied cloud exceeds max_voxels; increase resolution or limit");
      }
    }
  }
  if (occupied.empty()) {throw std::invalid_argument("Cloud contains no finite points");}
  // Insert once per key, so duplicate samples do not change occupancy probabilities.
  for (const auto & key : occupied) {tree.updateNode(key, true, true);}
  tree.updateInnerOccupancy();
  response.occupied_voxels = static_cast<uint32_t>(occupied.size());
  auto & centers = response.voxel_centers;
  centers.header = cloud.header;
  sensor_msgs::PointCloud2Modifier modifier(centers);
  modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
    "y", 1, sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(occupied.size());
  centers.is_dense = true;
  sensor_msgs::PointCloud2Iterator<float> x(centers, "x"), y(centers, "y"), z(centers, "z");
  for (const auto & key : occupied) {
    const auto center = tree.keyToCoord(key);
    *x = center.x(); *y = center.y(); *z = center.z();
    ++x; ++y; ++z;
  }
  tree.toMaxLikelihood();
  tree.prune();
  if (!octomap_msgs::binaryMapToMsg(tree, response.octomap) || response.octomap.data.empty()) {
    throw std::runtime_error("Failed to serialize occupied OctoMap");
  }
  response.octomap.header = cloud.header;
  response.success = true;
  response.message = "OK";
}
}  // namespace preentend_perception

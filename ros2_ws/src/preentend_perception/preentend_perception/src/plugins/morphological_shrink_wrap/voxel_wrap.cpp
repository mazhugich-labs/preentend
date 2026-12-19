#include "morphological_shrink_wrap.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <openvdb/openvdb.h>
#include <openvdb/tools/LevelSetUtil.h>
#include <openvdb/tools/Morphology.h>
#include <openvdb/tools/TopologyToLevelSet.h>
#include <openvdb/tools/VolumeToMesh.h>
#include <tbb/parallel_for.h>

namespace preentend_perception::morphological_shrink_wrap
{
namespace
{
void check_shutdown()
{
  if (!rclcpp::ok()) {throw std::runtime_error("Morphological shrink wrap interrupted by ROS shutdown");}
}
struct RosInterrupter
{
  void start(const char * = nullptr) {}
  void end() {}
  bool wasInterrupted(int = -1) const {return !rclcpp::ok();}
};

openvdb::FloatGrid::Ptr level_set(const openvdb::BoolGrid &mask)
{
  RosInterrupter interrupter;
  // No implicit closing, extra dilation or smoothing: those would change the
  // topology after our explicit morphological operations.
  auto sdf = openvdb::tools::topologyToLevelSet(mask, 3, 0, 0, 0, &interrupter);
  check_shutdown();
  return sdf;
}

TriangleMesh extract(const openvdb::BoolGrid &mask, uint64_t max_vertices)
{
  std::vector<openvdb::Vec3s> vertices;
  std::vector<openvdb::Vec4I> quads;
  const auto sdf = level_set(mask);
  openvdb::tools::volumeToMesh(*sdf, vertices, quads, 0.);
  check_shutdown();
  if (vertices.size() > max_vertices) {
    throw std::runtime_error("Extracted mesh exceeds algorithm.max_vertices; increase voxel_size or the budget");
  }
  TriangleMesh mesh;
  mesh.vertices.reserve(vertices.size());
  mesh.triangles.reserve(2 * quads.size());
  for (const auto &p : vertices) {mesh.vertices.push_back({p.x(), p.y(), p.z()});}
  for (const auto &q : quads) {
    // Choose the shorter diagonal of the (possibly nonplanar) dual-grid quad.
    if ((vertices[q[0]] - vertices[q[2]]).lengthSqr() <=
        (vertices[q[1]] - vertices[q[3]]).lengthSqr()) {
      mesh.triangles.push_back({q[0], q[1], q[2]});
      mesh.triangles.push_back({q[0], q[2], q[3]});
    } else {
      mesh.triangles.push_back({q[0], q[1], q[3]});
      mesh.triangles.push_back({q[1], q[2], q[3]});
    }
  }
  return mesh;
}
}  // namespace

TriangleMesh wrap(const std::vector<Point3> &points, const TriangleMesh &local_surface,
                  const Settings &settings, const rclcpp::Logger &logger)
{
  openvdb::initialize();
  const double voxel = settings.voxel_size;
  Point3 low = points.front(), high = low;
  for (const auto &p : points) {
    for (size_t axis = 0; axis < 3; ++axis) {
      low[axis] = std::min(low[axis], p[axis]);
      high[axis] = std::max(high[axis], p[axis]);
    }
  }
  openvdb::Coord min, max;
  for (size_t axis = 0; axis < 3; ++axis) {
    min[axis] = static_cast<int32_t>(std::floor(low[axis] / voxel)) - 1;
    max[axis] = static_cast<int32_t>(std::ceil(high[axis] / voxel)) + 1;
  }
  const size_t nx = static_cast<size_t>(max.x() - min.x()) + 1;
  const size_t ny = static_cast<size_t>(max.y() - min.y()) + 1;
  const size_t nz = static_cast<size_t>(max.z() - min.z()) + 1;
  const WindingField field(local_surface, settings.winding_opening_angle);
  std::unique_ptr<WindingField> exact;
  if (settings.winding_opening_angle > 0.) {exact = std::make_unique<WindingField>(local_surface, 0.);}
  std::vector<uint8_t> inside(nx * ny * nz);
  tbb::parallel_for(tbb::blocked_range<size_t>(0, inside.size()), [&](const auto &range) {
    if (!rclcpp::ok()) {return;}
    for (size_t i = range.begin(); i != range.end(); ++i) {
      const Point3 p{(min.x() + static_cast<int32_t>(i % nx)) * voxel,
        (min.y() + static_cast<int32_t>((i / nx) % ny)) * voxel,
        (min.z() + static_cast<int32_t>(i / (nx * ny))) * voxel};
      double winding = std::abs(field(p));
      // Avoid approximate classification close to the chosen isovalue.
      if (exact && std::abs(winding - settings.winding_threshold) < .1) {
        winding = std::abs((*exact)(p));
      }
      inside[i] = winding >= settings.winding_threshold;
    }
  });
  check_shutdown();
  auto original = openvdb::BoolGrid::create(false);
  original->setTransform(openvdb::math::Transform::createLinearTransform(voxel));
  {
    auto accessor = original->getAccessor();
    for (size_t i = 0; i < inside.size(); ++i) {
      if (inside[i]) {
        accessor.setValueOn(openvdb::Coord(min.x() + static_cast<int32_t>(i % nx),
          min.y() + static_cast<int32_t>((i / nx) % ny),
          min.z() + static_cast<int32_t>(i / (nx * ny))), true);
      }
    }
    // Keep observed surface cells even where an incomplete/open patch has an
    // ambiguous winding number. Erosion may never delete these protected cells.
    for (const auto &p : points) {
      accessor.setValueOn(openvdb::Coord::round(openvdb::Vec3d(p.data()) / voxel), true);
    }
  }
  inside.clear();
  inside.shrink_to_fit();
  RCLCPP_INFO(logger, "Morphological wrap: classified %zu grid cells, %lu protected voxels",
    nx * ny * nz, original->activeVoxelCount());
  auto mask = original->deepCopy();
  for (int step = 0; step < settings.topological_sphere_level; ++step) {
    check_shutdown();
    openvdb::tools::dilateActiveValues(mask->tree(), 1,
      openvdb::tools::NN_FACE_EDGE_VERTEX, openvdb::tools::PRESERVE_TILES);
  }
  RCLCPP_INFO(logger, "Morphological wrap: dilation finished (%lu voxels)", mask->activeVoxelCount());
  // Only the external wrap is wanted. This operation requires a proper SDF
  // with an active band on BOTH sides of its boundary, not a binary sign grid.
  // With only negative active voxels it can mislabel entire root-node regions.
  mask = openvdb::tools::extractEnclosedRegion(*level_set(*mask));
  if (mask->activeVoxelCount() > settings.max_grid_voxels) {
    throw std::runtime_error("Cavity-fill result exceeds algorithm.max_grid_voxels");
  }
  RCLCPP_INFO(logger, "Morphological wrap: cavity fill finished (%lu voxels)", mask->activeVoxelCount());
  mask->tree().topologyUnion(original->tree());
  auto mesh = extract(*mask, settings.max_vertices);
  if (!validate(mesh, settings.require_genus_zero)) {
    throw std::runtime_error("Dilated surface is not a single valid closed " +
      std::string(settings.require_genus_zero ? "genus-zero " : "") +
      "mesh; increase topological_sphere_level or voxel_size, or check cloud coverage");
  }
  int eroded = 0;
  for (; eroded < settings.topological_sphere_level; ++eroded) {
    check_shutdown();
    auto candidate = mask->deepCopy();
    openvdb::tools::erodeActiveValues(candidate->tree(), 1,
      openvdb::tools::NN_FACE_EDGE_VERTEX, openvdb::tools::PRESERVE_TILES);
    candidate->tree().topologyUnion(original->tree());
    auto surface = extract(*candidate, settings.max_vertices);
    if (!validate(surface, settings.require_genus_zero)) {break;}
    mask = std::move(candidate);
    mesh = std::move(surface);
  }
  RCLCPP_INFO(logger, "Morphological wrap: accepted %d/%d erosion layers, %zu vertices before fitting",
    eroded, settings.topological_sphere_level, mesh.vertices.size());
  return mesh;
}
}  // namespace preentend_perception::morphological_shrink_wrap

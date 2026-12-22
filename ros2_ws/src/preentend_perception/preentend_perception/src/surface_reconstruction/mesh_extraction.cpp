#include "mesh_extraction.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <openvdb/openvdb.h>
#include <openvdb/io/File.h>
#include <openvdb/tools/VolumeToMesh.h>
#include <rclcpp/rclcpp.hpp>

namespace preentend_perception::mesh_extraction
{
Mesh extract_mesh(const std::filesystem::path &input, const Settings &settings)
{
  openvdb::io::File file(input.string());
  file.open();
  const auto grids = file.getGrids();
  file.close();
  openvdb::FloatGrid::Ptr selected;
  size_t candidates = 0;
  for (const auto &grid : *grids) {
    const bool match = settings.grid_name.empty() ?
      (grid->isType<openvdb::FloatGrid>() && grid->getGridClass() == openvdb::GRID_LEVEL_SET) :
      grid->getName() == settings.grid_name;
    if (match) {
      ++candidates;
      selected = openvdb::gridPtrCast<openvdb::FloatGrid>(grid);
    }
  }
  if (candidates != 1 || !selected) {
    throw std::invalid_argument("Select exactly one FloatGrid LEVEL_SET using grid_name, or leave it empty for auto-selection");
  }
  if (selected->getGridClass() != openvdb::GRID_LEVEL_SET || selected->empty()) {
    throw std::invalid_argument("SDF must be a nonempty FloatGrid LEVEL_SET");
  }
  if (selected->activeVoxelCount() > static_cast<uint64_t>(settings.max_active_voxels)) {
    throw std::invalid_argument("SDF exceeds max_active_voxels");
  }
  if (!selected->transform().isLinear() || !selected->hasUniformVoxels()) {
    throw std::invalid_argument("SDF transform must be linear with uniform voxel size");
  }
  const auto bounds = selected->evalActiveVoxelBoundingBox();
  const openvdb::Vec3d centre = bounds.min().asVec3d() * .5 + bounds.max().asVec3d() * .5;
  const auto origin = selected->indexToWorld(centre);
  const auto voxel = selected->voxelSize();
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(origin[axis]) || !std::isfinite(voxel[axis]) || voxel[axis] <= 0.) {
      throw std::invalid_argument("SDF transform must be finite with positive voxel size");
    }
  }
  if (!std::isfinite(selected->background()) || selected->background() <= 0.) {
    throw std::invalid_argument("SDF background must be positive and finite");
  }
  const auto sign = selected->getMetadata<openvdb::StringMetadata>("sign_convention");
  if (sign && sign->value() != "negative_inside") {
    throw std::invalid_argument("SDF sign_convention must be negative_inside");
  }
  double minimum = selected->background();
  for (auto value = selected->cbeginValueAll(); value; ++value) {
    if (!std::isfinite(*value)) {
      throw std::invalid_argument("SDF contains nonfinite values");
    }
    minimum = std::min(minimum, static_cast<double>(*value));
  }
  if (!(minimum < 0. && minimum < settings.isovalue && settings.isovalue < selected->background())) {
    throw std::invalid_argument("SDF has no interior, or isovalue lies outside its resolved distance band");
  }
  Mesh mesh;
  const auto frame = selected->getMetadata<openvdb::StringMetadata>("frame_id");
  if (frame) {
    mesh.frame = frame->value();
    if (std::any_of(mesh.frame.begin(), mesh.frame.end(), [](unsigned char ch) {return ch <= 32 || ch == 127;})) {
      throw std::invalid_argument("SDF frame_id must not contain whitespace or control characters");
    }
  }
  // VolumeToMesh returns float world-space points. Remove the world translation
  // during extraction, then restore it in double precision for the PLY output.
  auto transform = selected->transform().copy();
  transform->postTranslate(-origin);
  selected->setTransform(transform);
  std::vector<openvdb::Vec3s> points;
  std::vector<openvdb::Vec3I> triangles;
  std::vector<openvdb::Vec4I> quads;
  if (!rclcpp::ok()) {
    throw std::runtime_error("SDF-to-mesh conversion interrupted by ROS shutdown");
  }
  openvdb::tools::volumeToMesh(*selected, points, triangles, quads,
    settings.isovalue, settings.adaptivity);
  if (!rclcpp::ok()) {
    throw std::runtime_error("SDF-to-mesh conversion interrupted by ROS shutdown");
  }
  if (points.empty() || (triangles.empty() && quads.empty()) ||
      points.size() > std::numeric_limits<uint32_t>::max()) {
    throw std::runtime_error("OpenVDB produced an empty or oversized mesh");
  }
  mesh.vertices.reserve(points.size());
  for (const auto &point : points) {
    const openvdb::Vec3d world = openvdb::Vec3d(point) + origin;
    if (!std::isfinite(world.x()) || !std::isfinite(world.y()) || !std::isfinite(world.z())) {
      throw std::runtime_error("OpenVDB produced a nonfinite mesh vertex");
    }
    mesh.vertices.push_back({world.x(), world.y(), world.z()});
  }
  mesh.triangles.reserve(triangles.size() + 2 * quads.size());
  struct Edge {uint32_t count = 0; int orientation = 0;};
  std::unordered_map<uint64_t, Edge> edges;
  double signed_volume = 0.;
  auto add_triangle = [&](uint32_t a, uint32_t b, uint32_t c) {
      if (a >= points.size() || b >= points.size() || c >= points.size() || a == b || b == c || c == a) {
        throw std::runtime_error("OpenVDB produced invalid triangle indices");
      }
      const openvdb::Vec3d pa(points[a]), pb(points[b]), pc(points[c]);
      const auto cross = (pb - pa).cross(pc - pa);
      if (!std::isfinite(cross.lengthSqr()) || cross.lengthSqr() == 0.) {
        throw std::runtime_error("OpenVDB produced a degenerate triangle");
      }
      mesh.triangles.push_back({a, b, c});
      signed_volume += pa.dot(pb.cross(pc)) / 6.;
      for (const auto &pair : {std::array<uint32_t, 2>{a, b}, {b, c}, {c, a}}) {
        const uint64_t key = (uint64_t{std::min(pair[0], pair[1])} << 32) | std::max(pair[0], pair[1]);
        auto &edge = edges[key];
        ++edge.count;
        edge.orientation += pair[0] < pair[1] ? 1 : -1;
      }
    };
  for (const auto &triangle : triangles) {
    add_triangle(triangle[0], triangle[1], triangle[2]);
  }
  for (const auto &quad : quads) {
    for (int i = 0; i < 4; ++i) {
      if (quad[i] >= points.size()) {
        throw std::runtime_error("OpenVDB produced invalid quad indices");
      }
    }
    if ((points[quad[0]] - points[quad[2]]).lengthSqr() <=
        (points[quad[1]] - points[quad[3]]).lengthSqr()) {
      add_triangle(quad[0], quad[1], quad[2]);
      add_triangle(quad[0], quad[2], quad[3]);
    } else {
      add_triangle(quad[0], quad[1], quad[3]);
      add_triangle(quad[1], quad[2], quad[3]);
    }
  }
  for (const auto &entry : edges) {
    if (entry.second.count != 2 || entry.second.orientation != 0) {
      throw std::runtime_error("Extracted mesh is not closed with consistently oriented edges; try adaptivity=0.0");
    }
  }
  if (!std::isfinite(signed_volume) || signed_volume == 0.) {
    throw std::runtime_error("Extracted mesh has no finite enclosed volume");
  }
  // Preserve outward winding, including for transforms containing a reflection.
  if (signed_volume < 0.) {
    for (auto &triangle : mesh.triangles) {
      std::swap(triangle[1], triangle[2]);
    }
  }
  return mesh;
}
}  // namespace preentend_perception::mesh_extraction

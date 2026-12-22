#include "sdf_smoothing.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <openvdb/openvdb.h>
#include <openvdb/io/File.h>
#include <openvdb/tools/LevelSetFilter.h>
#include <rclcpp/rclcpp.hpp>

namespace preentend_perception::sdf_smoothing
{
namespace
{
struct RosInterrupter
{
  void start(const char * = nullptr) {}
  void end() {}
  bool wasInterrupted(int = -1) const {return !rclcpp::ok();}
};

void check_grid(const openvdb::FloatGrid &grid, const Settings &settings)
{
  if (grid.getGridClass() != openvdb::GRID_LEVEL_SET || grid.empty()) {
    throw std::invalid_argument("SDF must be a nonempty FloatGrid with grid class LEVEL_SET");
  }
  if (grid.activeVoxelCount() > static_cast<uint64_t>(settings.max_active_voxels)) {
    throw std::invalid_argument("SDF exceeds max_active_voxels");
  }
  if (!grid.transform().isLinear() || !grid.hasUniformVoxels()) {
    throw std::invalid_argument("SDF transform must be linear with uniform voxel size");
  }
  const auto dx = grid.voxelSize()[0];
  const auto origin = grid.indexToWorld(openvdb::Vec3d(0.));
  if (!std::isfinite(dx) || dx <= 0. || !std::isfinite(grid.background()) ||
      grid.background() <= 0.) {
    throw std::invalid_argument("SDF voxel size and exterior background must be positive and finite");
  }
  for (int axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(origin[axis])) {
      throw std::invalid_argument("SDF transform contains nonfinite coordinates");
    }
  }
  // The tracker uses a three-voxel finite-difference stencil. Gaussian kernels
  // additionally need room for their support inside the input narrow band.
  const int required = settings.algorithm == "gaussian" ? std::max(3, settings.kernel_width + 1) : 3;
  if (grid.background() / dx + 1e-5 < required) {
    throw std::invalid_argument("SDF exterior band must be at least " + std::to_string(required) +
      " voxels wide for this filter; regenerate mesh_sdf.vdb with wider bands");
  }
  if (grid.tree().hasActiveTiles()) {
    throw std::invalid_argument("SDF must have voxelized active values (no active tiles)");
  }
  bool negative = false, positive = false;
  for (auto value = grid.cbeginValueAll(); value; ++value) {
    if (!std::isfinite(*value)) {
      throw std::invalid_argument("SDF contains nonfinite values");
    }
    if (value.isValueOn()) {
      negative = negative || *value < 0.f;
      positive = positive || *value > 0.f;
    } else if (*value < 0.f && -(*value) / dx + 1e-5 < required) {
      throw std::invalid_argument("SDF interior band must be at least " + std::to_string(required) +
        " voxels wide for this filter; regenerate mesh_sdf.vdb with wider bands");
    }
  }
  if (!negative || !positive) {
    throw std::invalid_argument("SDF has no resolved interior/exterior interface; smoothing may have erased it");
  }
  const auto sign = grid.getMetadata<openvdb::StringMetadata>("sign_convention");
  if (sign && sign->value() != "negative_inside") {
    throw std::invalid_argument("SDF sign_convention must be negative_inside");
  }
}
}  // namespace

uint64_t smooth_file(const std::filesystem::path &input, const std::filesystem::path &output,
  const std::string &source_id, const Settings &settings)
{
  openvdb::io::File input_file(input.string());
  input_file.open();
  auto grids = input_file.getGrids();
  const auto file_metadata = input_file.getMetadata();
  input_file.close();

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
    throw std::invalid_argument(settings.grid_name.empty() ?
      "Expected exactly one FloatGrid LEVEL_SET; set grid_name to select one explicitly" :
      "grid_name must select exactly one FloatGrid in mesh_sdf.vdb");
  }
  check_grid(*selected, settings);
  RosInterrupter interrupter;
  openvdb::tools::LevelSetFilter<openvdb::FloatGrid, openvdb::FloatGrid, RosInterrupter>
    filter(*selected, &interrupter);
  for (int iteration = 0; iteration < settings.iterations; ++iteration) {
    if (!rclcpp::ok()) {
      throw std::runtime_error("Curvature smoothing interrupted by ROS shutdown");
    }
    if (settings.algorithm == "mean_curvature") {
      filter.meanCurvature();
    } else if (settings.algorithm == "laplacian") {
      filter.laplacian();
    } else if (settings.algorithm == "gaussian") {
      filter.gaussian(settings.kernel_width);
    } else {
      throw std::invalid_argument("Unknown smoothing algorithm: " + settings.algorithm);
    }
    check_grid(*selected, settings);
  }
  if (!rclcpp::ok()) {
    throw std::runtime_error("Curvature smoothing interrupted by ROS shutdown");
  }
  selected->insertMeta("source_sdf", openvdb::StringMetadata(source_id));
  selected->insertMeta("sdf_smoothing_algorithm", openvdb::StringMetadata(settings.algorithm));
  selected->insertMeta("sdf_smoothing_iterations", openvdb::Int32Metadata(settings.iterations));
  selected->insertMeta("sdf_smoothing_kernel_width", openvdb::Int32Metadata(settings.kernel_width));
  // LevelSetFilter tracks and reinitializes distances after each step, using
  // the exterior background as the common interior/exterior clamp magnitude.
  // Canonicalize inactive clamps as well: asymmetric source bands can leave
  // untouched deep-interior tiles at their original saturation distance.
  for (auto value = selected->beginValueOff(); value; ++value) {
    value.setValue(std::copysign(selected->background(), *value));
  }
  const double half_width = selected->background() / selected->voxelSize()[0];
  selected->insertMeta("exterior_band_width", openvdb::DoubleMetadata(half_width));
  selected->insertMeta("interior_band_width", openvdb::DoubleMetadata(half_width));
  openvdb::io::File output_file(output.string());
  output_file.write(*grids, *file_metadata);
  output_file.close();
  return selected->activeVoxelCount();
}
}  // namespace preentend_perception::sdf_smoothing

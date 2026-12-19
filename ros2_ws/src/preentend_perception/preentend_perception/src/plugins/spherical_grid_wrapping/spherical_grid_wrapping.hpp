#pragma once

#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/surface_reconstruction.hpp"

namespace preentend_perception::spherical_grid_wrapping
{
struct Settings
{
  double angular_resolution_deg = 5.;
  std::vector<double> sphere_center;
  double center_offset = 0.;
  int pca_axis = 0;
  double sphere_radius = 0.;
  double search_radius = 0.;
  double contraction_step = 0.;
  int neighbor_stop_steps = 2;
  int max_iterations = 10000;
  uint64_t max_queries = 20000000;
  uint64_t max_vertices = 250000;
  bool require_closed = false;
  bool keep_largest_component = false;
};

struct Grid
{
  std::vector<Point3> directions;
  std::vector<std::vector<uint32_t>> neighbors;
  std::vector<std::array<uint32_t, 3>> triangles;
};

Grid make_grid(double angular_resolution_deg, uint64_t max_vertices);
TriangleMesh reconstruct(const std::vector<Point3> &points, const Settings &settings,
                         const rclcpp::Logger &logger);
TriangleMesh validate_and_clean(const TriangleMesh &surface, const Settings &settings);
}  // namespace preentend_perception::spherical_grid_wrapping

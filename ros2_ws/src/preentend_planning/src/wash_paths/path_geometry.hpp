#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>
#include "mesh_geometry.hpp"

namespace preentend_planning::wash_paths
{
using Point = std::array<double, 3>;
struct Curve
{
  unsigned int robot_id;
  std::string name;
  std::vector<Point> points;
  std::vector<Point> normals;
  std::vector<std::array<double, 4>> orientations;
  std::vector<Point> tool_points;
  double tool_length = 0.;
  double length;
  Point plane_normal{};
  double plane_offset = 0.;
  size_t index = 0;
  double reference_distance = 0.;
};
struct Options
{
  double y_offset;
  double z_offset;
  double point_spacing;
  double tool_offset;
  double normal_smoothing_radius;
  size_t normal_smoothing_iterations;
  double max_normal_step_angle;
  double heading_blend_threshold;
  bool tool_z_points_to_surface;
  double tolerance;
  bool front_at_positive_x;
  size_t max_mesh_faces;
  size_t max_path_points;
  size_t max_paths_per_robot;
  size_t max_reference_faces;
  size_t max_total_path_points;
};
struct Spacing
{
  unsigned int robot_id;
  double reference_length;
  size_t interval_count;
  double spacing;
  std::vector<Point> sample_points;
};
struct Plan
{
  std::vector<Curve> curves;
  std::vector<Spacing> spacing;
};
// Geometry follows PrepareTrajectoryPlanning: X length, Y robot 1, Z up.
// With a ready callback, completed curves are emitted instead of retained in Plan.curves.
// Ready runs once per matching pair on the producer thread; cancellation may run on worker threads.
using PairReady = std::function<void(const std::array<Curve, 2> &)>;
using CheckCanceled = std::function<void()>;
Plan plan(const Mesh &mesh, const Geometry &geometry, const Options &options, double width_max,
  const PairReady &ready = {}, const CheckCanceled &check_canceled = {});
void add_tool_poses(const Mesh &local_mesh, const Geometry &geometry, const Options &options, Plan &plan);
std::vector<Point> reference_geodesic(const Mesh &mesh, const Point &start, const Point &end);
std::vector<std::vector<Point>> sections(const Mesh &mesh, const Point &normal, double offset);
}  // namespace preentend_planning::wash_paths

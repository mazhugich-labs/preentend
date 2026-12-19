#pragma once

#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/surface_reconstruction.hpp"

namespace preentend_perception::morphological_shrink_wrap
{
struct Settings
{
  double voxel_size = 0.;
  int grid_resolution = 96;
  int topological_sphere_level = 15;
  double winding_threshold = .5;
  double winding_opening_angle = .25;
  bool require_genus_zero = true;
  int projection_iterations = 5;
  double projection_relaxation = .5;
  double smoothing_relaxation = .2;
  double projection_step_limit = 1.;
  int remeshing_iterations = 0;
  double target_edge_length = 0.;
  uint64_t max_grid_voxels = 16777216;
  uint64_t max_vertices = 250000;
};

TriangleMesh triangulate(const std::vector<Point3> &points);
TriangleMesh wrap(const std::vector<Point3> &points, const TriangleMesh &local_surface,
                  const Settings &settings, const rclcpp::Logger &logger);
// Reorients a valid connected closed mesh outwards. No changes on failure.
bool validate(TriangleMesh &mesh, bool require_genus_zero);
TriangleMesh fit(TriangleMesh mesh, const std::vector<Point3> &points,
                 const Settings &settings, const rclcpp::Logger &logger);

// Triangle solid-angle sum, accelerated with an area-dipole hierarchy. An
// opening angle of zero evaluates all solid angles exactly (double precision).
class WindingField
{
public:
  WindingField(const TriangleMesh &surface, double opening_angle);
  double operator()(const Point3 &point) const;

private:
  struct Triangle {Point3 a, b, c, center, area; double weight;};
  struct Node
  {
    Point3 center{}, area{};
    double radius = 0.;
    size_t begin = 0, end = 0, left = 0, right = 0;
  };
  size_t build(size_t begin, size_t end);
  double query(size_t node, const Point3 &point) const;
  std::vector<Triangle> triangles_;
  std::vector<Node> nodes_;
  double opening_angle_;
};
}  // namespace preentend_perception::morphological_shrink_wrap

#include "geometry.hpp"

#include <cmath>
#include <stdexcept>
#include <CGAL/Polygon_mesh_processing/measure.h>
#include <CGAL/Polygon_mesh_processing/remesh.h>

namespace preentend_perception::morphological_shrink_wrap
{
void remesh(Mesh &mesh, double edge_length, int iterations, uint64_t max_vertices)
{
  namespace PMP = CGAL::Polygon_mesh_processing;
  const double predicted = 1.2 * PMP::area(mesh) / (edge_length * edge_length);
  if (!std::isfinite(predicted) || predicted > max_vertices) {
    throw std::runtime_error("Remeshing estimate exceeds algorithm.max_vertices; increase target_edge_length");
  }
  PMP::isotropic_remeshing(mesh.faces(), edge_length, mesh,
    CGAL::parameters::number_of_iterations(iterations));
  if (!rclcpp::ok()) {throw std::runtime_error("Morphological shrink wrap interrupted");}
  if (mesh.number_of_vertices() > max_vertices) {
    throw std::runtime_error("Remeshed surface exceeds algorithm.max_vertices");
  }
}
}  // namespace preentend_perception::morphological_shrink_wrap

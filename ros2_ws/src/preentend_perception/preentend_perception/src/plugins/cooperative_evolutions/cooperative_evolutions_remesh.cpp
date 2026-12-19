#include "cooperative_evolutions_geometry.hpp"

#include <stdexcept>
#include <cmath>
#include <algorithm>
#include <CGAL/Polygon_mesh_processing/remesh.h>

namespace preentend_perception::cooperative
{
void remesh(Mesh &mesh, double edge_length, int iterations, size_t max_vertices)
{
  double area = 0.;
  for (const auto f : mesh.faces()) {
    const auto h = mesh.halfedge(f);
    const Vec a = vector(mesh.point(mesh.source(h))), b = vector(mesh.point(mesh.target(h)));
    const Vec c = vector(mesh.point(mesh.target(mesh.next(h))));
    area += .5 * (b - a).cross(c - a).norm();
  }
  // The initial inner sphere is much smaller than the coarse epsilon. Keep
  // enough triangles to represent it rather than collapsing its entire mesh.
  edge_length = std::min(edge_length, 1.5 * std::sqrt(area / 100.));
  if (!std::isfinite(edge_length) || edge_length <= 0.) {
    throw std::runtime_error("Degenerate cooperative front before remeshing");
  }
  if (area / (edge_length * edge_length) > 2. * max_vertices) {
    throw std::runtime_error("Requested cooperative front resolution exceeds algorithm.max_vertices");
  }
  CGAL::Polygon_mesh_processing::isotropic_remeshing(faces(mesh), edge_length, mesh,
    CGAL::parameters::number_of_iterations(iterations));
  mesh.collect_garbage();
  if (mesh.number_of_vertices() > max_vertices) {
    throw std::runtime_error("Cooperative evolution exceeded algorithm.max_vertices; increase edge length");
  }
}
}  // namespace preentend_perception::cooperative

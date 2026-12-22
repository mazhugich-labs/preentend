#include "cooperative_evolutions_geometry.hpp"

#include <CGAL/Polygon_mesh_processing/repair_self_intersections.h>
#include <CGAL/boost/graph/helpers.h>

namespace preentend_perception::cooperative
{
namespace
{
bool well_formed(const Mesh &mesh)
{
  if (mesh.number_of_faces() == 0 || !CGAL::is_valid_polygon_mesh(mesh) ||
      !CGAL::is_closed(mesh) || !CGAL::is_triangle_mesh(mesh)) {
    return false;
  }
  for (const auto v : mesh.vertices()) {
    if (!vector(mesh.point(v)).allFinite()) {
      return false;
    }
  }
  for (const auto f : mesh.faces()) {
    const auto h = mesh.halfedge(f);
    const auto &a = mesh.point(mesh.source(h)), &b = mesh.point(mesh.target(h));
    const auto &c = mesh.point(mesh.target(mesh.next(h)));
    if (CGAL::collinear(a, b, c)) {
      return false;
    }
  }
  return true;
}
}  // namespace

bool valid(const Mesh &mesh)
{
  return well_formed(mesh) && !CGAL::Polygon_mesh_processing::does_self_intersect(mesh);
}

bool repair(Mesh &mesh)
{
  // Intersection routines require nondegenerate triangles. Reject a collapsed
  // trial step so the caller can backtrack before invoking those routines.
  if (!well_formed(mesh)) {
    return false;
  }
  if (CGAL::Polygon_mesh_processing::does_self_intersect(mesh)) {
    // CGAL performs local smoothing followed by patch removal/retriangulation;
    // allow topology changes rather than locking the fronts to sphere topology.
    CGAL::Polygon_mesh_processing::experimental::remove_self_intersections(mesh,
      CGAL::parameters::preserve_genus(false).use_smoothing(true).number_of_iterations(3));
  }
  mesh.collect_garbage();
  return valid(mesh);
}
}  // namespace preentend_perception::cooperative

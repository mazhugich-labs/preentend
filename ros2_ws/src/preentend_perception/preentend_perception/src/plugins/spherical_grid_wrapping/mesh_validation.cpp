#include "spherical_grid_wrapping.hpp"

#include <cmath>
#include <stdexcept>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/repair.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/iterator.h>

namespace preentend_perception::spherical_grid_wrapping
{
TriangleMesh validate_and_clean(const TriangleMesh &surface, const Settings &settings)
{
  namespace PMP = CGAL::Polygon_mesh_processing;
  using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
  using Mesh = CGAL::Surface_mesh<Kernel::Point_3>;
  std::vector<Kernel::Point_3> points;
  for (const auto &p : surface.vertices) {
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) {
      throw std::runtime_error("Spherical wrapping produced nonfinite coordinates");
    }
    points.emplace_back(p[0], p[1], p[2]);
  }
  std::vector<std::vector<size_t>> faces;
  for (const auto &face : surface.triangles) {
    faces.push_back({face[0], face[1], face[2]});
  }
  // Missing rays can leave patches touching only at a vertex. CGAL can split
  // such vertices to obtain an orientable manifold polygon soup. Geometric
  // intersections remaining after this combinatorial repair are rejected below.
  PMP::orient_polygon_soup(points, faces);
  if (!PMP::is_polygon_soup_a_polygon_mesh(faces)) {
    throw std::runtime_error("Spherical wrapping produced nonmanifold surface patches");
  }
  Mesh mesh;
  PMP::polygon_soup_to_polygon_mesh(points, faces, mesh);
  if (settings.keep_largest_component) {PMP::keep_largest_connected_components(mesh, 1);}
  PMP::remove_isolated_vertices(mesh);
  mesh.collect_garbage();
  if (!rclcpp::ok()) {throw std::runtime_error("Spherical grid wrapping interrupted");}
  if (mesh.number_of_faces() == 0 || !CGAL::is_valid_polygon_mesh(mesh) ||
      !CGAL::is_triangle_mesh(mesh)) {
    throw std::runtime_error("Spherical wrapping did not produce a valid triangle mesh");
  }
  if (mesh.number_of_vertices() > settings.max_vertices) {
    throw std::runtime_error("Repaired spherical mesh exceeds algorithm.max_vertices");
  }
  if (settings.require_closed && !CGAL::is_closed(mesh)) {
    throw std::runtime_error("External surface is open; increase scan coverage/search_radius or "
      "adjust sphere placement, or disable algorithm.require_closed for a surface patch");
  }
  for (const auto f : mesh.faces()) {
    const auto h = mesh.halfedge(f);
    if (CGAL::collinear(mesh.point(mesh.source(h)), mesh.point(mesh.target(h)),
                        mesh.point(mesh.target(mesh.next(h))))) {
      throw std::runtime_error("Spherical wrapping produced a degenerate triangle");
    }
  }
  if (PMP::does_self_intersect(mesh)) {
    throw std::runtime_error("External spherical surface self-intersects; adjust angular resolution or sphere placement");
  }
  TriangleMesh result;
  for (const auto v : mesh.vertices()) {
    const auto &p = mesh.point(v);
    result.vertices.push_back({p.x(), p.y(), p.z()});
  }
  for (const auto f : mesh.faces()) {
    std::array<uint32_t, 3> face;
    size_t i = 0;
    for (const auto v : CGAL::vertices_around_face(mesh.halfedge(f), mesh)) {
      face.at(i++) = v.idx();
    }
    result.triangles.push_back(face);
  }
  return result;
}
}  // namespace preentend_perception::spherical_grid_wrapping

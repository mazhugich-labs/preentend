#include "geometry.hpp"

#include <cmath>
#include <stdexcept>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/iterator.h>

namespace preentend_perception::morphological_shrink_wrap
{
Mesh to_mesh(const TriangleMesh &surface)
{
  Mesh mesh;
  for (const auto &p : surface.vertices) {
    if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) {
      throw std::runtime_error("Morphological wrap produced nonfinite vertices");
    }
    mesh.add_vertex({p[0], p[1], p[2]});
  }
  for (const auto &f : surface.triangles) {
    for (auto v : f) {
      if (v >= mesh.number_of_vertices()) {throw std::runtime_error("Invalid surface vertex index");}
    }
    if (mesh.add_face(Mesh::Vertex_index(f[0]), Mesh::Vertex_index(f[1]),
                      Mesh::Vertex_index(f[2])) == Mesh::null_face()) {
      throw std::runtime_error("Morphological wrap produced nonmanifold or unoriented faces");
    }
  }
  return mesh;
}

TriangleMesh from_mesh(const Mesh &mesh)
{
  TriangleMesh result;
  std::vector<uint32_t> indices(mesh.num_vertices());
  for (const auto v : mesh.vertices()) {
    indices.at(v.idx()) = static_cast<uint32_t>(result.vertices.size());
    const auto &p = mesh.point(v);
    result.vertices.push_back({p.x(), p.y(), p.z()});
  }
  for (const auto f : mesh.faces()) {
    std::array<uint32_t, 3> face;
    size_t i = 0;
    for (const auto v : CGAL::vertices_around_face(mesh.halfedge(f), mesh)) {
      face.at(i++) = indices.at(v.idx());
    }
    result.triangles.push_back(face);
  }
  return result;
}

bool validate_mesh(Mesh &mesh, bool require_genus_zero)
{
  namespace PMP = CGAL::Polygon_mesh_processing;
  if (mesh.number_of_faces() == 0 || !CGAL::is_valid_polygon_mesh(mesh) ||
      !CGAL::is_triangle_mesh(mesh) || !CGAL::is_closed(mesh)) {return false;}
  for (const auto v : mesh.vertices()) {
    const auto &p = mesh.point(v);
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z()) ||
        mesh.is_isolated(v)) {return false;}
  }
  for (const auto f : mesh.faces()) {
    const auto h = mesh.halfedge(f);
    if (CGAL::collinear(mesh.point(mesh.source(h)), mesh.point(mesh.target(h)),
                        mesh.point(mesh.target(mesh.next(h))))) {return false;}
  }
  auto component = mesh.add_property_map<Mesh::Face_index, size_t>("f:component", 0).first;
  const auto count = PMP::connected_components(mesh, component);
  mesh.remove_property_map(component);
  if (count != 1) {return false;}
  const int64_t chi = static_cast<int64_t>(mesh.number_of_vertices()) -
    static_cast<int64_t>(mesh.number_of_edges()) + static_cast<int64_t>(mesh.number_of_faces());
  if (require_genus_zero && chi != 2) {return false;}
  if (PMP::does_self_intersect(mesh)) {return false;}
  if (!PMP::is_outward_oriented(mesh)) {PMP::reverse_face_orientations(mesh);}
  return true;
}

bool validate(TriangleMesh &surface, bool require_genus_zero)
{
  try {
    auto mesh = to_mesh(surface);
    if (!validate_mesh(mesh, require_genus_zero)) {return false;}
    surface = from_mesh(mesh);
    return true;
  } catch (const std::runtime_error &) {
    return false;
  }
}
}  // namespace preentend_perception::morphological_shrink_wrap

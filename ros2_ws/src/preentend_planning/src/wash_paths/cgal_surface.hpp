#pragma once

#include "path_geometry.hpp"
#include <stdexcept>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>

namespace preentend_planning::wash_paths
{
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Surface = CGAL::Surface_mesh<Kernel::Point_3>;
inline Surface surface(const Mesh &input)
{
  Surface mesh;
  std::vector<Surface::Vertex_index> vertices;
  for (const auto &p : input.vertices) {vertices.push_back(mesh.add_vertex({p[0], p[1], p[2]}));}
  for (const auto &t : input.triangles) {
    if (mesh.add_face(vertices.at(t[0]), vertices.at(t[1]), vertices.at(t[2])) == Surface::null_face()) {
      throw std::invalid_argument("Cannot construct a manifold triangle surface for path planning");
    }
  }
  return mesh;
}
}  // namespace preentend_planning::wash_paths

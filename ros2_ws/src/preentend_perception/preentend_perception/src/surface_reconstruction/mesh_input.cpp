#include "signed_distance.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/boost/graph/IO/PLY.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/iterator.h>

namespace preentend_perception::signed_distance
{
MeshInput read_mesh(const std::filesystem::path &path)
{
  using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
  using Mesh = CGAL::Surface_mesh<Kernel::Point_3>;
  Mesh surface;
  if (!CGAL::IO::read_PLY(path.string(), surface) || surface.number_of_faces() == 0 ||
      surface.number_of_vertices() == 0 || !CGAL::is_valid_polygon_mesh(surface)) {
    throw std::invalid_argument("Cannot read a nonempty valid polygon mesh from mesh.ply");
  }
  if (!CGAL::is_triangle_mesh(surface) || !CGAL::is_closed(surface)) {
    throw std::invalid_argument("mesh.ply must be a closed triangle mesh for signed distance conversion");
  }
  if (surface.number_of_vertices() > std::numeric_limits<int32_t>::max()) {
    throw std::invalid_argument("mesh.ply exceeds OpenVDB's vertex index limit");
  }
  MeshInput result;
  auto indices = surface.add_property_map<Mesh::Vertex_index, int32_t>("v:sdf_index", 0).first;
  for (const auto vertex : surface.vertices()) {
    indices[vertex] = static_cast<int32_t>(result.vertices.size());
    const auto &p = surface.point(vertex);
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) {
      throw std::invalid_argument("mesh.ply contains nonfinite coordinates");
    }
    result.vertices.push_back({p.x(), p.y(), p.z()});
  }
  for (const auto face : surface.faces()) {
    const auto h = surface.halfedge(face);
    if (CGAL::collinear(surface.point(surface.source(h)), surface.point(surface.target(h)),
        surface.point(surface.target(surface.next(h))))) {
      throw std::invalid_argument("mesh.ply contains a degenerate triangle");
    }
    std::array<int32_t, 3> triangle{};
    size_t i = 0;
    for (const auto v : CGAL::vertices_around_face(h, surface)) {
      triangle.at(i++) = indices[v];
    }
    result.triangles.push_back(triangle);
  }
  if (CGAL::Polygon_mesh_processing::does_self_intersect(surface)) {
    throw std::invalid_argument("mesh.ply contains self-intersections");
  }
  std::ifstream input(path, std::ios::binary);
  std::string line;
  while (std::getline(input, line)) {
    if (line.rfind("comment frame_id:", 0) == 0) {
      std::istringstream(line.substr(17)) >> result.frame;
    }
    if (line == "end_header" || line == "end_header\r") {
      break;
    }
  }
  return result;
}
}  // namespace preentend_perception::signed_distance

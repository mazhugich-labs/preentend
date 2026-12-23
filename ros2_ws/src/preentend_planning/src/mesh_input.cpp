#include "mesh_geometry.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/boost/graph/IO/PLY.h>
#include <CGAL/boost/graph/helpers.h>

namespace preentend_planning
{
Mesh read_mesh(const std::filesystem::path &path)
{
  using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
  using Surface = CGAL::Surface_mesh<Kernel::Point_3>;
  Mesh result;
  // Use one open file for metadata and geometry, even if another node atomically
  // replaces mesh.ply during this request.
  std::ifstream input(path, std::ios::binary);
  if (!input) {throw std::invalid_argument("Cannot open mesh.ply");}
  std::string line;
  while (std::getline(input, line)) {
    if (!line.empty() && line.back() == '\r') {line.pop_back();}
    if (line == "end_header") {break;}
    const std::string prefix = "comment frame_id: ";
    if (line.rfind(prefix, 0) == 0) {
      const auto frame = line.substr(prefix.size());
      if (!result.frame.empty() && result.frame != frame) {
        throw std::invalid_argument("mesh.ply has conflicting frame_id comments");
      }
      if (frame.empty() || frame.find_first_of(" \t\r\n") != std::string::npos) {
        throw std::invalid_argument("mesh.ply has an invalid frame_id comment");
      }
      result.frame = frame;
    }
  }
  input.clear();
  input.seekg(0);
  Surface surface;
  if (!CGAL::IO::read_PLY(input, surface) || surface.number_of_faces() == 0 ||
    !CGAL::is_valid_polygon_mesh(surface) || !CGAL::is_triangle_mesh(surface))
  {
    throw std::invalid_argument("mesh.ply must contain a nonempty valid triangle mesh");
  }
  if (surface.number_of_vertices() > std::numeric_limits<uint32_t>::max()) {
    throw std::invalid_argument("mesh.ply exceeds the vertex index limit");
  }
  auto indices = surface.add_property_map<Surface::Vertex_index, uint32_t>("v:preparation_index", 0).first;
  for (auto vertex : surface.vertices()) {
    indices[vertex] = static_cast<uint32_t>(result.vertices.size());
    const auto &p = surface.point(vertex);
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) {
      throw std::invalid_argument("mesh.ply contains nonfinite coordinates");
    }
    result.vertices.push_back({p.x(), p.y(), p.z()});
  }
  for (auto face : surface.faces()) {
    const auto h = surface.halfedge(face);
    const auto a = surface.source(h), b = surface.target(h), c = surface.target(surface.next(h));
    if (CGAL::collinear(surface.point(a), surface.point(b), surface.point(c))) {
      throw std::invalid_argument("mesh.ply contains a degenerate triangle");
    }
    result.triangles.push_back({indices[a], indices[b], indices[c]});
  }
  return result;
}
}  // namespace preentend_planning

#include "segmentation.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/boost/graph/IO/PLY.h>
#include <CGAL/boost/graph/helpers.h>

namespace preentend_perception::mesh_segmentation
{
mesh_extraction::Mesh read_mesh(const std::filesystem::path &path)
{
  using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
  using Surface = CGAL::Surface_mesh<Kernel::Point_3>;
  Surface surface;
  if (!CGAL::IO::read_PLY(path.string(), surface) || surface.number_of_faces() == 0 ||
    !CGAL::is_valid_polygon_mesh(surface) || !CGAL::is_triangle_mesh(surface))
  {
    throw std::invalid_argument("Input must be a nonempty valid triangle PLY mesh");
  }
  if (surface.number_of_vertices() > std::numeric_limits<uint32_t>::max()) {
    throw std::invalid_argument("Input exceeds the PLY vertex index limit");
  }
  mesh_extraction::Mesh result;
  // Match the reconstruction pipeline's frame metadata. Geometry stays in this frame.
  std::ifstream header(path, std::ios::binary);
  std::string line;
  while (std::getline(header, line)) {
    if (!line.empty() && line.back() == '\r') {line.pop_back();}
    if (line == "end_header") {break;}
    const std::string prefix = "comment frame_id: ";
    if (line.rfind(prefix, 0) == 0) {result.frame = line.substr(prefix.size());}
  }
  auto indices = surface.add_property_map<Surface::Vertex_index, uint32_t>("v:split_index", 0).first;
  for (auto vertex : surface.vertices()) {
    indices[vertex] = static_cast<uint32_t>(result.vertices.size());
    const auto &p = surface.point(vertex);
    if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) {
      throw std::invalid_argument("Input contains nonfinite coordinates");
    }
    result.vertices.push_back({p.x(), p.y(), p.z()});
  }
  for (auto face : surface.faces()) {
    const auto h = surface.halfedge(face);
    const auto a = surface.source(h), b = surface.target(h), c = surface.target(surface.next(h));
    if (CGAL::collinear(surface.point(a), surface.point(b), surface.point(c))) {
      throw std::invalid_argument("Input contains a degenerate triangle");
    }
    result.triangles.push_back({indices[a], indices[b], indices[c]});
  }
  return result;
}
}  // namespace preentend_perception::mesh_segmentation

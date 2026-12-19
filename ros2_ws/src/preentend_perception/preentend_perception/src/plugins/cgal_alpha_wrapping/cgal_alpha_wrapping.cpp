#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/alpha_wrap_3.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/iterator.h>
#include <pluginlib/class_list_macros.hpp>
#include "preentend_perception/surface_reconstruction.hpp"

namespace preentend_perception
{
class CgalAlphaWrapping : public SurfaceReconstruction
{
public:
  void configure(rclcpp::Node &node, const std::string &prefix) override
  {
    alpha_ = node.declare_parameter<double>(prefix + ".alpha", 0.1);
    offset_ = node.declare_parameter<double>(prefix + ".offset", 0.01);
    if (!std::isfinite(alpha_) || alpha_ <= 0.0 || !std::isfinite(offset_) || offset_ <= 0.0) {
      throw std::invalid_argument(prefix + ".alpha and .offset must be positive finite lengths in metres");
    }
  }

  TriangleMesh reconstruct(const std::vector<Point3> &points) override
  {
    // Deduplication prevents repeated samples from inflating the oracle input.
    auto unique = points;
    for (const auto &point : unique) {
      if (!std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);})) {
        throw std::invalid_argument("Alpha wrapping requires finite XYZ points");
      }
    }
    std::sort(unique.begin(), unique.end());
    unique.erase(std::unique(unique.begin(), unique.end()), unique.end());
    if (unique.size() < 4) {
      throw std::invalid_argument("Alpha wrapping requires at least four distinct finite points");
    }
    using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
    using Mesh = CGAL::Surface_mesh<Kernel::Point_3>;
    std::vector<Kernel::Point_3> input;
    input.reserve(unique.size());
    for (const auto &point : unique) {
      input.emplace_back(point[0], point[1], point[2]);
    }
    Mesh surface;
    CGAL::alpha_wrap_3(input, alpha_, offset_, surface);
    if (surface.number_of_faces() == 0 || !CGAL::is_triangle_mesh(surface) || !CGAL::is_closed(surface)) {
      throw std::runtime_error("CGAL alpha wrapping did not produce a nonempty closed triangle mesh");
    }
    if (surface.number_of_vertices() > std::numeric_limits<uint32_t>::max()) {
      throw std::runtime_error("Alpha-wrapped mesh exceeds the vertex index limit");
    }
    TriangleMesh result;
    result.vertices.reserve(surface.number_of_vertices());
    result.triangles.reserve(surface.number_of_faces());
    auto indices = surface.add_property_map<Mesh::Vertex_index, uint32_t>("v:output_index", 0).first;
    for (const auto vertex : surface.vertices()) {
      indices[vertex] = static_cast<uint32_t>(result.vertices.size());
      const auto &point = surface.point(vertex);
      result.vertices.push_back({CGAL::to_double(point.x()), CGAL::to_double(point.y()), CGAL::to_double(point.z())});
    }
    for (const auto face : surface.faces()) {
      std::array<uint32_t, 3> triangle;
      size_t corner = 0;
      for (const auto vertex : CGAL::vertices_around_face(surface.halfedge(face), surface)) {
        triangle.at(corner++) = indices[vertex];
      }
      result.triangles.push_back(triangle);
    }
    return result;
  }

private:
  double alpha_ = 0.1;
  double offset_ = 0.01;
};
}  // namespace preentend_perception

PLUGINLIB_EXPORT_CLASS(preentend_perception::CgalAlphaWrapping, preentend_perception::SurfaceReconstruction)

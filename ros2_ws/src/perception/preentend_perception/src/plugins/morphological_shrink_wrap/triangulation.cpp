#include "morphological_shrink_wrap.hpp"

#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Advancing_front_surface_reconstruction.h>

namespace preentend_perception::morphological_shrink_wrap
{
TriangleMesh triangulate(const std::vector<Point3> &points)
{
  using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
  std::vector<Kernel::Point_3> input;
  input.reserve(points.size());
  for (const auto &p : points) {input.emplace_back(p[0], p[1], p[2]);}
  std::vector<std::array<size_t, 3>> facets;
  CGAL::advancing_front_surface_reconstruction(input.begin(), input.end(), std::back_inserter(facets));
  if (!rclcpp::ok()) {throw std::runtime_error("Morphological shrink wrap interrupted");}
  TriangleMesh surface;
  surface.vertices = points;
  for (const auto &f : facets) {
    if (!CGAL::collinear(input.at(f[0]), input.at(f[1]), input.at(f[2]))) {
      surface.triangles.push_back({static_cast<uint32_t>(f[0]), static_cast<uint32_t>(f[1]),
                                  static_cast<uint32_t>(f[2])});
    }
  }
  if (surface.triangles.empty()) {
    throw std::runtime_error("CGAL advancing front could not triangulate the point cloud");
  }
  // Advancing front orients adjacent facets consistently, but separate patches
  // have independent signs. Pick the positive signed-volume/radial orientation
  // for each patch. For open patches this is a heuristic, not an inside oracle.
  std::vector<size_t> parent(surface.triangles.size());
  std::iota(parent.begin(), parent.end(), 0);
  auto root = [&](size_t index) {
    while (parent[index] != index) {
      parent[index] = parent[parent[index]];
      index = parent[index];
    }
    return index;
  };
  std::map<std::pair<uint32_t, uint32_t>, size_t> edges;
  for (size_t i = 0; i < surface.triangles.size(); ++i) {
    const auto &f = surface.triangles[i];
    for (size_t j = 0; j < 3; ++j) {
      auto edge = std::minmax(f[j], f[(j + 1) % 3]);
      const auto inserted = edges.emplace(edge, i);
      if (!inserted.second) {parent[root(i)] = root(inserted.first->second);}
    }
  }
  std::vector<double> volumes(parent.size(), 0.);
  for (size_t i = 0; i < surface.triangles.size(); ++i) {
    const auto &f = surface.triangles[i];
    const auto &a = points[f[0]], &b = points[f[1]], &c = points[f[2]];
    volumes[root(i)] += a[0] * (b[1] * c[2] - b[2] * c[1]) +
      a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
  }
  for (size_t i = 0; i < surface.triangles.size(); ++i) {
    if (volumes[root(i)] < 0.) {std::swap(surface.triangles[i][1], surface.triangles[i][2]);}
  }
  return surface;
}
}  // namespace preentend_perception::morphological_shrink_wrap

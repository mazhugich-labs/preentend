#include "cgal_surface.hpp"
#include <algorithm>
#include <cmath>
#include <CGAL/Surface_mesh_shortest_path.h>
#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_tree.h>

namespace preentend_planning::wash_paths
{
std::vector<Point> reference_geodesic(const Mesh &input, const Point &start, const Point &end)
{
  using Traits = CGAL::Surface_mesh_shortest_path_traits<Kernel, Surface>;
  using ShortestPaths = CGAL::Surface_mesh_shortest_path<Traits>;
  using Primitive = CGAL::AABB_face_graph_triangle_primitive<Surface>;
  using AabbTraits = CGAL::AABB_traits<Kernel, Primitive>;
  using Tree = CGAL::AABB_tree<AabbTraits>;
  const auto mesh = surface(input);
  ShortestPaths shortest(mesh);
  Tree tree;
  shortest.build_aabb_tree(tree);
  auto locate = [&](const Point &point) {
      auto location = shortest.locate<AabbTraits>(Kernel::Point_3(point[0], point[1], point[2]), tree);
      // Cut-edge endpoints can acquire tiny nonzero barycentric coordinates.
      // Classify them as edge/vertex points so the sequence tree propagates
      // across the correct adjacent faces instead of treating a sliver as interior.
      double sum = 0.;
      for (auto &value : location.second) {
        if (std::abs(value) < 1.e-12) {value = 0.;}
        if (std::abs(value-1.) < 1.e-12) {value = 1.;}
        if (value < 0. || value > 1.) {throw std::runtime_error("Invalid geodesic endpoint location");}
        sum += value;
      }
      if (sum <= 0.) {throw std::runtime_error("Invalid geodesic endpoint barycentric coordinates");}
      for (auto &value : location.second) {value /= sum;}
      return location;
    };
  const auto source = locate(start);
  shortest.add_source_point(source.first, source.second);
  const auto target = locate(end);
  std::vector<Kernel::Point_3> points;
  const auto distance = shortest.shortest_path_points_to_source_points(
    target.first, target.second, std::back_inserter(points));
  if (distance.first < 0. || points.size() < 2) {
    throw std::runtime_error("No connected surface geodesic joins the two boundary paths");
  }
  std::reverse(points.begin(), points.end());
  std::vector<Point> result;
  for (const auto &p : points) {result.push_back({p.x(), p.y(), p.z()});}
  return result;
}
}  // namespace preentend_planning::wash_paths

#include "cgal_surface.hpp"
#include <CGAL/Polygon_mesh_slicer.h>

namespace preentend_planning::wash_paths
{
std::vector<std::vector<Point>> sections(const Mesh &input, const Point &normal, double offset)
{
  const auto mesh = surface(input);
  CGAL::Polygon_mesh_slicer<Surface, Kernel> slicer(mesh);
  std::vector<std::vector<Kernel::Point_3>> polylines;
  slicer(Kernel::Plane_3(normal[0], normal[1], normal[2], -offset), std::back_inserter(polylines));
  std::vector<std::vector<Point>> result;
  for (const auto &polyline : polylines) {
    std::vector<Point> points;
    for (const auto &p : polyline) {points.push_back({p.x(), p.y(), p.z()});}
    result.push_back(std::move(points));
  }
  return result;
}
}  // namespace preentend_planning::wash_paths

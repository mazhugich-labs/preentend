#include "morphological_shrink_wrap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <Eigen/Geometry>

namespace preentend_perception::morphological_shrink_wrap
{
namespace
{
Eigen::Vector3d vector(const Point3 &p) {return {p[0], p[1], p[2]};}
Point3 point(const Eigen::Vector3d &p) {return {p.x(), p.y(), p.z()};}
constexpr double four_pi = 12.56637061435917295385;
}  // namespace

WindingField::WindingField(const TriangleMesh &surface, double opening_angle)
: opening_angle_(opening_angle)
{
  triangles_.reserve(surface.triangles.size());
  for (const auto &face : surface.triangles) {
    const auto a = vector(surface.vertices.at(face[0]));
    const auto b = vector(surface.vertices.at(face[1]));
    const auto c = vector(surface.vertices.at(face[2]));
    const Eigen::Vector3d area = .5 * (b - a).cross(c - a);
    triangles_.push_back({point(a), point(b), point(c), point((a + b + c) / 3.),
                          point(area), area.norm()});
  }
  nodes_.reserve(2 * triangles_.size());
  build(0, triangles_.size());
}

size_t WindingField::build(size_t begin, size_t end)
{
  const size_t index = nodes_.size();
  nodes_.emplace_back();
  Node node;
  node.begin = begin;
  node.end = end;
  Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  Eigen::Vector3d high = -low, center = Eigen::Vector3d::Zero(), area = center;
  double weight = 0.;
  for (size_t i = begin; i < end; ++i) {
    const auto &t = triangles_[i];
    for (const auto &p : {t.a, t.b, t.c}) {
      low = low.cwiseMin(vector(p));
      high = high.cwiseMax(vector(p));
    }
    center += t.weight * vector(t.center);
    weight += t.weight;
    area += vector(t.area);
  }
  center = weight > 0. ? Eigen::Vector3d(center / weight) : Eigen::Vector3d((low + high) * .5);
  node.center = point(center);
  node.area = point(area);
  node.radius = (high - center).cwiseAbs().cwiseMax((low - center).cwiseAbs()).norm();
  if (end - begin > 16) {
    Eigen::Index axis;
    (high - low).maxCoeff(&axis);
    const size_t middle = begin + (end - begin) / 2;
    std::nth_element(triangles_.begin() + begin, triangles_.begin() + middle, triangles_.begin() + end,
      [axis](const Triangle &a, const Triangle &b) {return a.center[axis] < b.center[axis];});
    node.left = build(begin, middle);
    node.right = build(middle, end);
  }
  nodes_[index] = node;
  return index;
}

double WindingField::query(size_t index, const Point3 &point) const
{
  const auto &node = nodes_[index];
  const Eigen::Vector3d delta = vector(node.center) - vector(point);
  const double distance = delta.norm();
  if (opening_angle_ > 0. && node.radius < opening_angle_ * distance) {
    return vector(node.area).dot(delta) / (distance * distance * distance);
  }
  if (node.left != 0) {return query(node.left, point) + query(node.right, point);}
  double sum = 0.;
  for (size_t i = node.begin; i < node.end; ++i) {
    const auto &t = triangles_[i];
    const Eigen::Vector3d a = vector(t.a) - vector(point);
    const Eigen::Vector3d b = vector(t.b) - vector(point);
    const Eigen::Vector3d c = vector(t.c) - vector(point);
    const double al = a.norm(), bl = b.norm(), cl = c.norm();
    sum += 2. * std::atan2(a.dot(b.cross(c)),
      al * bl * cl + a.dot(b) * cl + b.dot(c) * al + c.dot(a) * bl);
  }
  return sum;
}

double WindingField::operator()(const Point3 &point) const {return query(0, point) / four_pi;}
}  // namespace preentend_perception::morphological_shrink_wrap

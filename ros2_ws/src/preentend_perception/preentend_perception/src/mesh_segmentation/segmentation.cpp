#include "segmentation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

namespace preentend_perception::mesh_segmentation
{
namespace
{
using V3 = Eigen::Vector3d;
using V2 = Eigen::Vector2d;
V3 vector(const std::array<double, 3> &p) {return {p[0], p[1], p[2]};}
std::array<double, 3> array(const V3 &p) {return {p.x(), p.y(), p.z()};}
}

Result split(const mesh_extraction::Mesh &input, const Settings &settings)
{
  const V3 up = vector(settings.up).normalized();
  const V3 u = up.unitOrthogonal(), v = up.cross(u);
  const V3 anchor = vector(input.vertices.at(input.triangles.at(0)[0]));
  auto point = [&](uint32_t i) {return (vector(input.vertices.at(i)) - anchor).eval();};
  auto project = [&](const V3 &p) -> V2 {return {p.dot(u), p.dot(v)};};
  double total_area = 0.;
  V3 centroid = V3::Zero();
  for (const auto &t : input.triangles) {
    const V3 a = point(t[0]), b = point(t[1]), c = point(t[2]);
    const double area = .5 * (b-a).cross(c-a).norm();
    if (!(area > 0.) || !std::isfinite(area)) {
      throw std::invalid_argument("Mesh has degenerate triangles or unrepresentable scale");
    }
    centroid += area * ((a+b+c) / 3.);
    total_area += area;
  }
  if (!std::isfinite(total_area) || !centroid.allFinite()) {
    throw std::invalid_argument("Mesh surface moments overflow");
  }
  centroid /= total_area;
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  for (const auto &t : input.triangles) {
    const V3 pa = point(t[0]), pb = point(t[1]), pc = point(t[2]);
    const double weight = .5 * (pb-pa).cross(pc-pa).norm() / total_area;
    const V2 a = project(pa-centroid), b = project(pb-centroid), c = project(pc-centroid);
    const V2 sum = a+b+c;
    // Exact second moment of uniform area over a triangle; independent of tessellation.
    covariance += weight / 12. * (a*a.transpose() + b*b.transpose() +
      c*c.transpose() + sum*sum.transpose());
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(covariance);
  if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite() ||
    eigen.eigenvalues()[0] <= 0. ||
    eigen.eigenvalues()[1] < settings.minimum_axis_ratio * settings.minimum_axis_ratio * eigen.eigenvalues()[0])
  {
    throw std::invalid_argument("Cannot infer a distinct longitudinal axis; mesh is too symmetric or degenerate");
  }
  const V2 direction = eigen.eigenvectors().col(1);
  const V3 longitudinal = direction.x()*u + direction.y()*v;
  V3 normal = up.cross(longitudinal).normalized();
  const double alignment = normal.dot(vector(settings.robot_1_side).normalized());
  if (std::abs(alignment) < 1.e-6) {
    throw std::invalid_argument("robot_1_side_direction is parallel to the longitudinal axis; side assignment is ambiguous");
  }
  if (alignment < 0.) {normal = -normal;}
  double lo = std::numeric_limits<double>::infinity(), hi = -lo;
  // Use only referenced vertices: unused PLY vertices must not move the bounds.
  for (const auto &t : input.triangles) {
    for (auto index : t) {
      const double d = normal.dot(point(index));
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
  }
  const double middle = lo + .5*(hi-lo);
  if (hi-lo <= 2.*settings.plane_tolerance) {
    throw std::invalid_argument("Mesh width is smaller than the plane tolerance");
  }
  const V3 origin = centroid + normal*(middle-normal.dot(centroid));
  Result result;
  result.plane_origin = array(anchor+origin);
  result.plane_normal = array(normal);
  std::vector<V3> points;
  std::vector<double> distances;
  for (size_t i = 0; i < input.vertices.size(); ++i) {
    V3 p = point(static_cast<uint32_t>(i));
    double d = normal.dot(p)-middle;
    if (std::abs(d) <= settings.plane_tolerance) {p -= d*normal; d = 0.;}
    points.push_back(p);
    distances.push_back(d);
  }
  // Shared original-edge intersections give both halves identical seam coordinates.
  std::map<std::pair<uint32_t, uint32_t>, size_t> intersections;
  auto intersection = [&](uint32_t a, uint32_t b) -> size_t {
      if (distances[a] == 0.) {return a;}
      if (distances[b] == 0.) {return b;}
      const auto key = std::minmax(a, b);
      auto found = intersections.find(key);
      if (found != intersections.end()) {return found->second;}
      const double t = distances[key.first] / (distances[key.first]-distances[key.second]);
      V3 p = points[key.first] + t*(points[key.second]-points[key.first]);
      p -= (normal.dot(p)-middle)*normal;
      const size_t index = points.size();
      points.push_back(p);
      intersections.emplace(key, index);
      return index;
    };
  for (size_t side = 0; side < 2; ++side) {
    auto &mesh = result.meshes[side];
    mesh.frame = input.frame;
    std::map<size_t, uint32_t> remap;
    auto vertex = [&](size_t index) {
        auto found = remap.find(index);
        if (found != remap.end()) {return found->second;}
        if (mesh.vertices.size() >= std::numeric_limits<uint32_t>::max()) {
          throw std::runtime_error("Output exceeds the PLY vertex index limit");
        }
        const auto id = static_cast<uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back(array(anchor+points[index]));
        remap.emplace(index, id);
        return id;
      };
    const double sign = side == 0 ? 1. : -1.;
    for (const auto &t : input.triangles) {
      if (side == 1 && distances[t[0]] == 0. && distances[t[1]] == 0. && distances[t[2]] == 0.) {
        continue;  // Coplanar surface belongs to robot 1, without duplicating area.
      }
      std::vector<size_t> polygon;
      for (size_t j = 0; j < 3; ++j) {
        const auto a = t[j], b = t[(j+1)%3];
        const bool inside_a = sign*distances[a] >= 0., inside_b = sign*distances[b] >= 0.;
        if (inside_a) {polygon.push_back(a);}
        if (inside_a != inside_b) {polygon.push_back(intersection(a, b));}
      }
      polygon.erase(std::unique(polygon.begin(), polygon.end()), polygon.end());
      if (polygon.size() > 1 && polygon.front() == polygon.back()) {polygon.pop_back();}
      for (size_t j = 1; j+1 < polygon.size(); ++j) {
        const auto a = polygon[0], b = polygon[j], c = polygon[j+1];
        if ((points[b]-points[a]).cross(points[c]-points[a]).squaredNorm() == 0.) {continue;}
        mesh.triangles.push_back({vertex(a), vertex(b), vertex(c)});
      }
    }
    if (mesh.triangles.empty()) {throw std::invalid_argument("Split produced an empty robot mesh");}
  }
  return result;
}
}  // namespace preentend_perception::mesh_segmentation

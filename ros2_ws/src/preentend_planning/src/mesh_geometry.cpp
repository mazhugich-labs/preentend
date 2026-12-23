#include "mesh_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>

namespace preentend_planning
{
namespace
{
using V3 = Eigen::Vector3d;
using V2 = Eigen::Vector2d;
V3 vector(const std::array<double, 3> &v) {return {v[0], v[1], v[2]};}
std::array<double, 3> array(const V3 &v) {return {v.x(), v.y(), v.z()};}
}

Geometry fit_geometry(const Mesh &mesh, const Settings &settings)
{
  const V3 up = vector(settings.up).normalized();
  const V3 u = up.unitOrthogonal(), v = up.cross(u);
  // Rebase before computing moments so large world coordinates do not erase local detail.
  const V3 anchor = vector(mesh.vertices.at(mesh.triangles.at(0)[0]));
  auto point = [&](uint32_t i) {return (vector(mesh.vertices.at(i)) - anchor).eval();};
  auto project = [&](const V3 &p) -> V2 {return {p.dot(u), p.dot(v)};};
  double total_area = 0.;
  V3 centroid = V3::Zero();
  for (const auto &t : mesh.triangles) {
    const V3 a = point(t[0]), b = point(t[1]), c = point(t[2]);
    const double area = .5 * (b-a).cross(c-a).norm();
    if (!(area > 0.) || !std::isfinite(area)) {
      throw std::invalid_argument("Mesh has degenerate triangles or an unrepresentable scale");
    }
    centroid += area * ((a+b+c) / 3.);
    total_area += area;
  }
  if (!std::isfinite(total_area) || !centroid.allFinite()) {
    throw std::invalid_argument("Mesh surface moments overflow");
  }
  centroid /= total_area;
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  for (const auto &t : mesh.triangles) {
    const V3 pa = point(t[0]), pb = point(t[1]), pc = point(t[2]);
    const double weight = .5 * (pb-pa).cross(pc-pa).norm() / total_area;
    const V2 a = project(pa-centroid), b = project(pb-centroid), c = project(pc-centroid);
    const V2 sum = a+b+c;
    // Integrate uniform triangle area exactly, rather than counting vertices.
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
  const V2 primary = eigen.eigenvectors().col(1);
  const V3 longitudinal = primary.x()*u + primary.y()*v;
  V3 normal = up.cross(longitudinal).normalized();
  const double alignment = normal.dot(vector(settings.robot_1_side).normalized());
  if (std::abs(alignment) < 1.e-6) {
    throw std::invalid_argument("robot_1_side_direction is parallel to the longitudinal axis; side assignment is ambiguous");
  }
  if (alignment < 0.) {normal = -normal;}
  Eigen::Matrix3d rotation;
  rotation.col(0) = normal.cross(up).normalized();
  rotation.col(1) = normal;
  rotation.col(2) = up;
  V3 lo = V3::Constant(std::numeric_limits<double>::infinity());
  V3 hi = -lo;
  // Exclude unused PLY vertices from the fitted geometry.
  for (const auto &t : mesh.triangles) {
    for (auto index : t) {
      const V3 local = rotation.transpose() * point(index);
      lo = lo.cwiseMin(local);
      hi = hi.cwiseMax(local);
    }
  }
  const V3 size = hi-lo;
  const V3 center = anchor + rotation*(lo + .5*size);
  if (!size.allFinite() || !center.allFinite() ||
    (size.array() < settings.minimum_box_extent).any())
  {
    throw std::invalid_argument("Fitted box dimensions must be finite and at least minimum_box_extent");
  }
  Eigen::Quaterniond orientation(rotation);
  orientation.normalize();
  if (orientation.w() < 0.) {orientation.coeffs() *= -1.;}
  const double offset = -normal.dot(center);
  if (!std::isfinite(offset)) {throw std::invalid_argument("Separating plane offset overflows");}
  return {array(center), {orientation.x(), orientation.y(), orientation.z(), orientation.w()},
    array(size), array(normal), offset};
}
}  // namespace preentend_planning

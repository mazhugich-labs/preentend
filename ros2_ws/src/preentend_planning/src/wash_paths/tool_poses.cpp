#include "cgal_surface.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/boost/graph/helpers.h>

namespace preentend_planning::wash_paths
{
namespace
{
using V3 = Eigen::Vector3d;
V3 vector(const Point &p) {return {p[0], p[1], p[2]};}
Point array(const V3 &p) {return {p.x(), p.y(), p.z()};}

double angle(const V3 &a, const V3 &b) {return std::acos(std::clamp(a.dot(b), -1., 1.));}
V3 slerp(const V3 &a, const V3 &b, double fraction, const V3 &preferred_perpendicular)
{
  if (fraction <= 0.) {return a;}
  if (fraction >= 1.) {return b;}
  const double theta = angle(a, b);
  if (theta < 1.e-10) {return ((1.-fraction)*a+fraction*b).normalized();}
  V3 perpendicular = b-a.dot(b)*a;
  if (perpendicular.norm() < 1.e-12) {
    perpendicular = preferred_perpendicular-a*a.dot(preferred_perpendicular);
    if (perpendicular.norm() < 1.e-12) {perpendicular = a.unitOrthogonal();}
    else {perpendicular.normalize();}
  }
  else {perpendicular.normalize();}
  return (std::cos(fraction*theta)*a+std::sin(fraction*theta)*perpendicular).normalized();
}

std::vector<double> arc_positions(const std::vector<Point> &points)
{
  std::vector<double> arc(points.size(), 0.);
  for (size_t i = 1; i < points.size(); ++i) {
    arc[i] = arc[i-1]+(vector(points[i])-vector(points[i-1])).norm();
  }
  return arc;
}

template<typename Constrain>
void smooth_normals(std::vector<V3> &normals, const std::vector<double> &arc,
  const Options &options, const Constrain &constrain)
{
  const size_t count = normals.size();
  constrain(normals);
  if (options.normal_smoothing_radius > 0.) {
    for (size_t iteration = 0; iteration < options.normal_smoothing_iterations; ++iteration) {
      std::vector<V3> integral(count, V3::Zero());
      for (size_t i = 1; i < count; ++i) {
        integral[i] = integral[i-1]+.5*(normals[i-1]+normals[i])*(arc[i]-arc[i-1]);
      }
      auto at = [&](double position) -> V3 {
          if (position <= 0.) {return V3::Zero();}
          if (position >= arc.back()) {return integral.back();}
          const size_t right = static_cast<size_t>(std::upper_bound(arc.begin(), arc.end(), position)-arc.begin());
          const size_t left = right-1;
          const double span = arc[right]-arc[left], part = position-arc[left];
          if (span <= 0.) {return integral[left];}
          return integral[left]+part*normals[left]+.5*part*part/span*(normals[right]-normals[left]);
        };
      auto filtered = normals;
      for (size_t i = 0; i < count; ++i) {
        const double lo = std::max(0., arc[i]-options.normal_smoothing_radius);
        const double hi = std::min(arc.back(), arc[i]+options.normal_smoothing_radius);
        const V3 mean = at(hi)-at(lo);
        if (mean.norm() > 1.e-12) {filtered[i] = mean.normalized();}
      }
      normals.swap(filtered);
      constrain(normals);
    }
  }
}
}

void add_tool_poses(const Mesh &local_mesh, const Geometry &geometry, const Options &options, Plan &plan)
{
  using Primitive = CGAL::AABB_face_graph_triangle_primitive<Surface>;
  using Traits = CGAL::AABB_traits<Kernel, Primitive>;
  using Tree = CGAL::AABB_tree<Traits>;
  const auto mesh = surface(local_mesh);
  Tree tree(faces(mesh).first, faces(mesh).second, mesh);
  tree.accelerate_distance_queries();
  const auto &q = geometry.orientation;
  const Eigen::Matrix3d rotation = Eigen::Quaterniond(q[3], q[0], q[1], q[2]).toRotationMatrix();
  const V3 center = vector(geometry.center), longitudinal = rotation.col(0);
  std::vector<V3> vertex_normals(local_mesh.vertices.size(), V3::Zero());
  double signed_volume = 0.;
  for (const auto &t : local_mesh.triangles) {
    const V3 a = vector(local_mesh.vertices[t[0]]), b = vector(local_mesh.vertices[t[1]]), c = vector(local_mesh.vertices[t[2]]);
    const V3 n = (b-a).cross(c-a);
    for (auto index : t) {vertex_normals[index] += n;}
    signed_volume += a.dot(b.cross(c));
  }
  const double winding_sign = CGAL::is_closed(mesh) && signed_volume < 0. ? -1. : 1.;
  for (auto &normal : vertex_normals) {
    if (normal.norm() > 0.) {normal = winding_sign*normal.normalized();}
  }
  auto normal_at = [&](const Point &world_point) -> V3 {
      const V3 p = rotation.transpose()*(vector(world_point)-center);
      const auto closest = tree.closest_point_and_primitive(Kernel::Point_3(p.x(), p.y(), p.z()));
      const auto h = mesh.halfedge(closest.second);
      const std::array<Surface::Vertex_index, 3> vertices{mesh.source(h), mesh.target(h), mesh.target(mesh.next(h))};
      const V3 a = vector(local_mesh.vertices[vertices[0].idx()]);
      const V3 b = vector(local_mesh.vertices[vertices[1].idx()]);
      const V3 c = vector(local_mesh.vertices[vertices[2].idx()]);
      const V3 query(closest.first.x(), closest.first.y(), closest.first.z());
      const V3 cross = (b-a).cross(c-a);
      const double area = cross.squaredNorm();
      if (!(area > 0.) || !std::isfinite(area)) {throw std::runtime_error("Cannot estimate normals on a degenerate triangle");}
      double wb = (query-a).cross(c-a).dot(cross)/area;
      double wc = (b-a).cross(query-a).dot(cross)/area;
      double wa = 1.-wb-wc;
      wa = std::clamp(wa, 0., 1.); wb = std::clamp(wb, 0., 1.); wc = std::clamp(wc, 0., 1.);
      V3 normal = wa*vertex_normals[vertices[0].idx()]+wb*vertex_normals[vertices[1].idx()]+wc*vertex_normals[vertices[2].idx()];
      if (normal.norm() <= 1.e-12) {normal = winding_sign*cross;}
      return (rotation*normal.normalized()).normalized();
    };
  size_t total = 0;
  for (auto &curve : plan.curves) {
    std::vector<V3> normals;
    for (const auto &point : curve.points) {normals.push_back(normal_at(point));}
    const bool horizontal = curve.name == "lower_boundary";
    const bool longitudinal_boundary = curve.name == "longitudinal_boundary";
    const double side = curve.robot_id == 1 ? 1. : -1.;
    const auto arc = arc_positions(curve.points);
    auto project_normal = [&](const V3 &normal, size_t i, bool endpoint) -> V3 {
        V3 local_normal = rotation.transpose()*normal;
        if (longitudinal_boundary || endpoint) {local_normal.y() = 0.;}
        if (horizontal || endpoint) {local_normal.z() = 0.;}
        if (local_normal.norm() < 1.e-12) {
          // Projection can vanish on a flat face. Use an outward radial
          // direction in the same allowed plane, with a deterministic fallback.
          local_normal = rotation.transpose()*(vector(curve.points[i])-center);
          if (longitudinal_boundary || endpoint) {local_normal.y() = 0.;}
          if (horizontal || endpoint) {local_normal.z() = 0.;}
          if (local_normal.norm() < 1.e-12) {
            if (endpoint) {
              const double front = options.front_at_positive_x ? 1. : -1.;
              local_normal = V3(i == 0 ? front : -front, 0., 0.);
            } else {local_normal = longitudinal_boundary ? V3::UnitZ().eval() : V3(0., side, 0.);}
          }
        }
        return rotation*local_normal.normalized();
      };
    auto constrain = [&](std::vector<V3> &field) {
        for (size_t i = 0; i < field.size(); ++i) {field[i] = project_normal(field[i], i, false);}
        const V3 start = project_normal(field.front(), 0, true);
        const V3 finish = project_normal(field.back(), field.size()-1, true);
        const auto start_correction = Eigen::Quaterniond::FromTwoVectors(field.front(), start);
        const auto finish_correction = Eigen::Quaterniond::FromTwoVectors(field.back(), finish);
        // Taper the required endpoint correction through the same arc-length
        // radius as smoothing. Disjoint supports preserve both endpoint pins.
        const double radius = std::min(options.normal_smoothing_radius, .5*arc.back());
        if (radius > 0.) {
          for (size_t i = 0; i < field.size(); ++i) {
            const double distance = std::min(arc[i], arc.back()-arc[i]);
            if (distance < radius) {
              const double t = 1.-distance/radius;
              const double weight = t*t*(3.-2.*t);
              const auto &correction = arc[i] < .5*arc.back() ? start_correction : finish_correction;
              field[i] = Eigen::Quaterniond::Identity().slerp(weight, correction)*field[i];
            }
          }
        }
        field.front() = start;
        field.back() = finish;
        for (size_t i = 0; i < field.size(); ++i) {
          field[i] = project_normal(field[i], i, i == 0 || i+1 == field.size());
        }
      };
    // Constrain the initial estimates and every smoothing pass, before any standoff.
    smooth_normals(normals, arc, options, constrain);
    const V3 interpolation_guide = longitudinal_boundary ? rotation.col(2).eval() : (side*rotation.col(1)).eval();
    std::vector<Point> points{curve.points.front()};
    std::vector<V3> dense_normals{normals.front()};
    for (size_t i = 1; i < curve.points.size(); ++i) {
      const double turn = angle(normals[i-1], normals[i]);
      // Arc-length upper bound for the offset curve guarantees both surface
      // and TCP sample gaps remain <= point_spacing without skipping corners.
      const double bound = (vector(curve.points[i])-vector(curve.points[i-1])).norm()+options.tool_offset*turn;
      // Subdivision preserves pinned endpoint normals while bounding both
      // adjacent normal rotation and surface/TCP spacing.
      double angular_step = options.max_normal_step_angle;
      if (options.heading_blend_threshold > 0.) {
        const double separation = std::min(normals[i-1].cross(longitudinal).norm(), normals[i].cross(longitudinal).norm());
        if (separation <= options.heading_blend_threshold+turn) {
          // Resolve the heading blend with at least four angular samples per
          // blend radius near its bbox-X singularity, including pinned ends.
          angular_step = std::min(angular_step, .25*std::asin(options.heading_blend_threshold));
        }
      }
      const double needed = std::ceil(std::max(bound/options.point_spacing,
        turn/angular_step)/(1.+1.e-12));
      if (!std::isfinite(needed) || needed > options.max_path_points ||
        points.size()+static_cast<size_t>(needed) > options.max_path_points)
      {
        throw std::runtime_error("Tool interpolation exceeds max_path_points; increase point_spacing");
      }
      const size_t steps = std::max<size_t>(1, static_cast<size_t>(needed));
      V3 guide = interpolation_guide;
      if ((horizontal || longitudinal_boundary) && std::abs(normals[i-1].dot(guide)) > .99) {
        guide = longitudinal;  // Keep antipodal interpolation inside the boundary's plane.
      }
      for (size_t j = 1; j <= steps; ++j) {
        const double fraction = double(j)/steps;
        points.push_back(array(vector(curve.points[i-1])+fraction*(vector(curve.points[i])-vector(curve.points[i-1]))));
        dense_normals.push_back(slerp(normals[i-1], normals[i], fraction, guide));
      }
    }
    if (points.size() > options.max_total_path_points-total) {throw std::runtime_error("Tool interpolation exceeds max_total_path_points");}
    total += points.size();
    curve.points = std::move(points);
    for (const auto &normal : dense_normals) {curve.normals.push_back(array(normal));}
    for (size_t i = 0; i < curve.points.size(); ++i) {
      const V3 position = vector(curve.points[i])+options.tool_offset*dense_normals[i];
      if (!position.allFinite()) {throw std::runtime_error("Tool offset produces nonfinite TCP positions");}
      curve.tool_points.push_back(array(position));
      if (i > 0) {curve.tool_length += (position-vector(curve.tool_points[i-1])).norm();}
    }
    std::vector<V3> tangents;
    const V3 plane_normal = vector(curve.plane_normal).normalized();
    for (size_t i = 0; i < curve.points.size(); ++i) {
      const size_t lo = i == 0 ? 0 : i-1, hi = std::min(i+1, curve.points.size()-1);
      V3 tangent = vector(curve.tool_points[hi])-vector(curve.tool_points[lo]);
      tangent -= dense_normals[i]*tangent.dot(dense_normals[i]);
      if (tangent.norm() < 1.e-10) {tangent = plane_normal.cross(dense_normals[i]);}
      if (tangent.norm() < 1.e-10) {throw std::runtime_error("Cannot determine a tangent tool X axis");}
      tangents.push_back(tangent.normalized());
    }
    // A continuous guide orthogonal to both the normal and bbox X resolves
    // headings near N=+/-X, including every pinned endpoint. Orient the line
    // field consistently instead of flipping when its cross product changes sign.
    std::vector<V3> singular_guides;
    for (const auto &normal : dense_normals) {
      const V3 guide = normal.cross(longitudinal);
      singular_guides.push_back(guide.norm() > 1.e-10 ? guide.normalized().eval() : V3::Zero().eval());
    }
    const V3 preferred_guide = horizontal ? rotation.col(2).eval() : plane_normal;
    V3 previous_guide = preferred_guide;
    for (const auto &guide : singular_guides) {
      if (guide.norm() > .5) {
        previous_guide = guide.dot(preferred_guide) < 0. ? -guide : guide;
        break;
      }
    }
    for (auto &guide : singular_guides) {
      if (guide.norm() < .5) {guide = previous_guide;}
      else if (guide.dot(previous_guide) < 0.) {guide = -guide;}
      previous_guide = guide;
    }
    const double desired = curve.robot_id == 1 ? 1. : -1.;
    double strongest = 0., default_sign = 1.;
    for (const auto &tangent : tangents) {
      const double projection = tangent.dot(longitudinal);
      if (std::abs(projection) > strongest) {
        strongest = std::abs(projection);
        default_sign = desired*projection < 0. ? -1. : 1.;
      }
    }
    Eigen::Quaterniond previous = Eigen::Quaterniond::Identity();
    for (size_t i = 0; i < curve.points.size(); ++i) {
      V3 x = tangents[i];
      const double projection = x.dot(longitudinal);
      x *= std::abs(projection) > 1.e-10 ? (desired*projection < 0. ? -1. : 1.) : default_sign;
      if (options.heading_blend_threshold > 0. && std::abs(projection) < options.heading_blend_threshold) {
        const V3 preferred = desired*longitudinal;
        V3 reference = preferred-dense_normals[i]*preferred.dot(dense_normals[i]);
        const double singular = std::max(0., 1.-reference.norm()/options.heading_blend_threshold);
        reference += singular*singular_guides[i];
        if (reference.norm() > 1.e-10) {
          reference.normalize();
          const double t = 1.-std::abs(projection)/options.heading_blend_threshold;
          const double weight = t*t*(3.-2.*t);
          x = ((1.-weight)*x+weight*reference).normalized();
        }
      }
      const V3 z = (options.tool_z_points_to_surface ? -1. : 1.)*dense_normals[i];
      const V3 y = z.cross(x).normalized();
      x = y.cross(z).normalized();
      Eigen::Matrix3d axes;
      axes.col(0) = x; axes.col(1) = y; axes.col(2) = z;
      Eigen::Quaterniond orientation(axes);
      orientation.normalize();
      if (i > 0 && orientation.dot(previous) < 0.) {orientation.coeffs() *= -1.;}
      curve.orientations.push_back({orientation.x(), orientation.y(), orientation.z(), orientation.w()});
      previous = orientation;
    }
  }
}
}  // namespace preentend_planning::wash_paths

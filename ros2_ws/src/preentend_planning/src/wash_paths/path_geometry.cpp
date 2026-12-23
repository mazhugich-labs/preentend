#include "path_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace preentend_planning::wash_paths
{
namespace
{
using V3 = Eigen::Vector3d;
V3 vector(const Point &p) {return {p[0], p[1], p[2]};}
Point array(const V3 &p) {return {p.x(), p.y(), p.z()};}
double distance(const Point &a, const Point &b) {return (vector(a)-vector(b)).norm();}

std::vector<std::vector<Point>> clipped_arcs(const std::vector<Point> &contour,
  size_t axis, double sign, double offset, double tolerance)
{
  std::vector<std::vector<Point>> result;
  for (size_t i = 1; i < contour.size(); ++i) {
    Point a = contour[i-1], b = contour[i];
    const double da = sign*a[axis]-offset, db = sign*b[axis]-offset;
    if (da < -tolerance && db < -tolerance) {continue;}
    if (da < -tolerance || db < -tolerance) {
      const double t = da/(da-db);
      Point cut = array(vector(a) + t*(vector(b)-vector(a)));
      cut[axis] = sign*offset;
      if (da < -tolerance) {a = cut;} else {b = cut;}
    }
    if (std::abs(sign*a[axis]-offset) <= tolerance) {a[axis] = sign*offset;}
    if (std::abs(sign*b[axis]-offset) <= tolerance) {b[axis] = sign*offset;}
    if (distance(a, b) <= tolerance) {continue;}
    if (result.empty() || distance(result.back().back(), a) > tolerance) {
      result.push_back({a, b});
    } else {result.back().push_back(b);}
  }
  if (result.size() > 1 && distance(result.back().back(), result.front().front()) <= tolerance) {
    auto joined = std::move(result.back());
    joined.insert(joined.end(), result.front().begin()+1, result.front().end());
    result.pop_back();
    result.front() = std::move(joined);
  }
  return result;
}

std::vector<Point> boundary(const std::vector<std::vector<Point>> &contours,
  size_t axis, double sign, double offset, const Options &options,
  const std::vector<Point> *matching_endpoints = nullptr, const Point *through = nullptr)
{
  std::vector<Point> best;
  double span = options.tolerance;
  for (const auto &contour : contours) {
    for (auto &arc : clipped_arcs(contour, axis, sign, offset, options.tolerance)) {
      if (arc.size() < 2 || std::abs(sign*arc.front()[axis]-offset) > options.tolerance ||
        std::abs(sign*arc.back()[axis]-offset) > options.tolerance)
      {
        continue;
      }
      const bool starts_positive = arc.front()[0] > arc.back()[0];
      if (starts_positive != options.front_at_positive_x) {std::reverse(arc.begin(), arc.end());}
      if (matching_endpoints &&
        (distance(arc.front(), matching_endpoints->front()) > 10.*options.tolerance ||
        distance(arc.back(), matching_endpoints->back()) > 10.*options.tolerance))
      {
        continue;
      }
      if (through) {
        double closest = std::numeric_limits<double>::infinity();
        for (size_t i = 1; i < arc.size(); ++i) {
          const V3 a = vector(arc[i-1]), delta = vector(arc[i])-a;
          const double t = delta.squaredNorm() == 0. ? 0. :
            std::clamp((vector(*through)-a).dot(delta)/delta.squaredNorm(), 0., 1.);
          closest = std::min(closest, (vector(*through)-a-t*delta).norm());
        }
        if (closest > 10.*options.tolerance) {continue;}
      }
      const double candidate = std::abs(arc.back()[0]-arc.front()[0]);
      if (candidate > span) {span = candidate; best = std::move(arc);}
    }
  }
  if (best.empty()) {
    throw std::invalid_argument(matching_endpoints ?
      "No section contour connects both shared endpoints through the requested anchor" :
      "No front-to-rear horizontal contour arc has both endpoints at the requested y_offset");
  }
  return best;
}

Point midsection_point(const std::vector<Point> &curve, bool upper, double sign, double tolerance)
{
  Point result{};
  double score = -std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < curve.size(); ++i) {
    const auto &a = curve[i-1], &b = curve[i];
    if (std::min(a[0], b[0]) > tolerance || std::max(a[0], b[0]) < -tolerance) {continue;}
    std::vector<Point> candidates;
    if (std::abs(b[0]-a[0]) <= tolerance) {
      if (std::abs(a[0]) <= tolerance) {candidates = {a, b};}
    } else {
      const double t = std::clamp(-a[0]/(b[0]-a[0]), 0., 1.);
      candidates.push_back(array(vector(a)+t*(vector(b)-vector(a))));
    }
    for (const auto &p : candidates) {
      const double candidate = upper ? p[2] : sign*p[1];
      if (candidate > score) {score = candidate; result = p;}
    }
  }
  if (!std::isfinite(score)) {
    throw std::invalid_argument("A boundary path does not intersect the bbox X=0 midsection");
  }
  return result;
}

std::vector<Point> equal_samples(const std::vector<Point> &reference, size_t count, double length)
{
  std::vector<Point> samples{reference.front()};
  size_t segment = 1;
  double before = 0.;
  for (size_t i = 1; i < count; ++i) {
    const double target = length*(double(i)/count);
    while (segment+1 < reference.size() && before+distance(reference[segment-1], reference[segment]) < target) {
      before += distance(reference[segment-1], reference[segment]);
      ++segment;
    }
    const double part = distance(reference[segment-1], reference[segment]);
    const double t = part == 0. ? 0. : std::clamp((target-before)/part, 0., 1.);
    samples.push_back(array(vector(reference[segment-1]) + t*(vector(reference[segment])-vector(reference[segment-1]))));
  }
  samples.push_back(reference.back());
  return samples;
}

Curve world_curve(unsigned int robot, const std::string &name, const std::vector<Point> &local,
  const Eigen::Matrix3d &rotation, const V3 &center, const Options &options)
{
  Curve curve;
  curve.robot_id = robot;
  curve.name = name;
  curve.length = 0.;
  if (local.size() < 2) {throw std::runtime_error("A planned curve has fewer than two surface points");}
  curve.points.push_back(array(center + rotation*vector(local.front())));
  for (size_t i = 1; i < local.size(); ++i) {
    const double length = distance(local[i-1], local[i]);
    if (!std::isfinite(length)) {throw std::runtime_error("Nonfinite surface path length");}
    if (length <= options.tolerance) {continue;}
    const double samples = std::ceil(length/options.point_spacing);
    if (!std::isfinite(samples) || samples > options.max_path_points ||
      curve.points.size()+static_cast<size_t>(samples) > options.max_path_points)
    {
      throw std::runtime_error("Planned path exceeds max_path_points; increase point_spacing");
    }
    const size_t count = std::max<size_t>(1, static_cast<size_t>(samples));
    for (size_t j = 1; j <= count; ++j) {
      const V3 p = vector(local[i-1]) + (double(j)/count)*(vector(local[i])-vector(local[i-1]));
      curve.points.push_back(array(center+rotation*p));
    }
    curve.length += length;
  }
  if (curve.points.size() < 2) {throw std::runtime_error("Planned surface path is degenerate");}
  return curve;
}
}

Plan plan(const Mesh &mesh, const Geometry &geometry, const Options &options, double width_max,
  const PairReady &ready, const CheckCanceled &check_canceled)
{
  const auto checkpoint = [&]() {if (check_canceled) {check_canceled();}};
  checkpoint();
  if (mesh.triangles.size() > options.max_mesh_faces) {throw std::invalid_argument("Mesh exceeds max_mesh_faces");}
  const V3 center = vector(geometry.center), size = vector(geometry.size);
  const auto &q = geometry.orientation;
  const Eigen::Quaterniond quaternion(q[3], q[0], q[1], q[2]);
  const Eigen::Matrix3d rotation = quaternion.toRotationMatrix();
  // Height is measured from the mesh origin in the preparation box's up direction.
  const double z_cut = options.z_offset - rotation.col(2).dot(center);
  if (options.y_offset >= size.y()/2-options.tolerance) {
    throw std::invalid_argument("y_offset must lie inside both halves of the prepared box");
  }
  if (z_cut <= -size.z()/2+options.tolerance || z_cut >= size.z()/2-options.tolerance) {
    throw std::invalid_argument("z_offset must cut through the mesh height, above its bottom and below its top");
  }
  Mesh local = mesh;
  for (auto &p : local.vertices) {p = array(rotation.transpose()*(vector(p)-center));}
  for (const auto &t : local.triangles) {
    for (auto index : t) {
      const V3 p = vector(local.vertices.at(index));
      if ((p.cwiseAbs().array() > size.array()/2+10.*options.tolerance).any()) {
        throw std::invalid_argument("Preparation box does not enclose this mesh; check jobs folders and scan version");
      }
    }
  }
  const auto contours = sections(local, {0., 0., 1.}, z_cut);
  struct Half
  {
    unsigned int robot;
    double sign, length, spacing = 0., previous_angle = 1.5707963267948966;
    std::vector<Point> edge, longitudinal, reference, samples;
  };
  auto prepare_half = [&](unsigned int robot) {
      checkpoint();
      Half half;
      half.robot = robot;
      half.sign = robot == 1 ? 1. : -1.;
      half.edge = boundary(contours, 1, half.sign, options.y_offset, options);
      const auto profiles = sections(local, {0., 1., 0.}, half.sign*options.y_offset);
      half.longitudinal = boundary(profiles, 2, 1., z_cut, options, &half.edge);
      for (const auto &p : half.longitudinal) {
        if (std::abs(p[1]-half.sign*options.y_offset) > 10.*options.tolerance ||
          p[2] < z_cut-10.*options.tolerance)
        {
          throw std::runtime_error("Longitudinal section escaped its offset XZ plane or height range");
        }
      }
      const Point start = midsection_point(half.longitudinal, true, half.sign, options.tolerance);
      const Point finish = midsection_point(half.edge, false, half.sign, options.tolerance);
      if (local.triangles.size() > options.max_reference_faces) {
        throw std::invalid_argument("Mesh exceeds max_reference_faces for geodesic spacing");
      }
      // Each task constructs its own CGAL surface and shortest-path state.
      half.reference = reference_geodesic(local, start, finish);
      checkpoint();
      for (const auto &p : half.reference) {
        if (half.sign*p[1] < options.y_offset-10.*options.tolerance || p[2] < z_cut-10.*options.tolerance) {
          throw std::runtime_error("The shortest surface reference leaves the working half; it cannot define this fan");
        }
      }
      if (distance(half.reference.front(), start) > 10.*options.tolerance ||
        distance(half.reference.back(), finish) > 10.*options.tolerance)
      {
        throw std::runtime_error("Surface reference endpoints do not coincide with the boundary midsection points");
      }
      std::reverse(half.reference.begin(), half.reference.end());
      half.length = 0.;
      for (size_t i = 1; i < half.reference.size(); ++i) {
        half.length += distance(half.reference[i-1], half.reference[i]);
      }
      if (!std::isfinite(half.length) || half.length <= options.tolerance) {
        throw std::invalid_argument("The two boundary paths have no usable surface separation");
      }
      return half;
    };
  std::array<std::future<Half>, 2> preparation{
    std::async(std::launch::async, prepare_half, 1), std::async(std::launch::async, prepare_half, 2)};
  std::array<Half, 2> halves{preparation[0].get(), preparation[1].get()};
  const double gaps = std::ceil(std::max(halves[0].length, halves[1].length)/width_max);
  if (!std::isfinite(gaps) || gaps >= options.max_paths_per_robot) {
    throw std::invalid_argument("Requested width_max needs more than max_paths_per_robot section paths");
  }
  const size_t count = std::max<size_t>(1, static_cast<size_t>(gaps));
  Plan result;
  for (auto &half : halves) {
    half.spacing = half.length/count;
    half.samples = equal_samples(half.reference, count, half.length);
    Spacing info{half.robot, half.length, count, half.spacing, {}};
    for (const auto &sample : half.samples) {info.sample_points.push_back(array(center+rotation*vector(sample)));}
    result.spacing.push_back(std::move(info));
  }
  auto build_curve = [&](Half &half, size_t index) {
      checkpoint();
      const auto &sample = half.samples[index];
      if (half.sign*sample[1] < options.y_offset-10.*options.tolerance || sample[2] < z_cut-10.*options.tolerance) {
        throw std::runtime_error("Surface reference escaped its working half");
      }
      const V3 a = vector(half.edge.front()), b = vector(half.edge.back());
      V3 normal;
      double offset;
      std::vector<Point> path;
      std::string name;
      if (index == 0) {
        normal = V3(0., 0., -1.); offset = z_cut;
        path = half.edge; name = "lower_boundary";
      } else if (index == count) {
        normal = V3(0., half.sign, 0.); offset = -options.y_offset;
        path = half.longitudinal; name = "longitudinal_boundary";
      } else {
        const double angle = std::atan2(half.sign*(sample[1]-a.y()), sample[2]-a.z());
        if (angle >= half.previous_angle-1.e-10 || angle <= 1.e-10) {
          throw std::runtime_error("Surface reference does not define distinct ordered intermediate fan planes");
        }
        half.previous_angle = angle;
        normal = (b-a).cross(vector(sample)-a);
        if (normal.norm() <= options.tolerance) {
          throw std::runtime_error("A reference sample is collinear with the shared path endpoints");
        }
        normal.normalize();
        if (half.sign*normal.y() < 0.) {normal = -normal;}
        offset = -normal.dot(a);
        path = boundary(sections(local, array(normal), -offset), 1, half.sign,
          options.y_offset, options, &half.edge, &sample);
        name = "intermediate_boundary_" + std::to_string(index);
      }
      auto curve = world_curve(half.robot, name, path, rotation, center, options);
      const V3 world_normal = rotation*normal;
      curve.plane_normal = array(world_normal);
      curve.plane_offset = offset-world_normal.dot(center);
      curve.index = index;
      curve.reference_distance = index*half.spacing;
      Plan one;
      one.curves.push_back(std::move(curve));
      add_tool_poses(local, geometry, options, one);
      checkpoint();
      return std::move(one.curves.front());
    };
  size_t total_points = 0;
  for (size_t index = 0; index <= count; ++index) {
    checkpoint();
    std::array<std::future<Curve>, 2> jobs{
      std::async(std::launch::async, [&]() {return build_curve(halves[0], index);}),
      std::async(std::launch::async, [&]() {return build_curve(halves[1], index);})};
    std::array<Curve, 2> pair{jobs[0].get(), jobs[1].get()};
    for (const auto &curve : pair) {
      if (curve.points.size() > options.max_total_path_points-total_points) {
        throw std::invalid_argument("Planned curves exceed max_total_path_points");
      }
      total_points += curve.points.size();
    }
    checkpoint();
    if (ready) {ready(pair);}
    else {for (auto &curve : pair) {result.curves.push_back(std::move(curve));}}
  }
  return result;
}
}  // namespace preentend_planning::wash_paths

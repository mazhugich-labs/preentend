#include "spherical_grid_wrapping.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Fuzzy_sphere.h>
#include <CGAL/Orthogonal_k_neighbor_search.h>
#include <CGAL/Search_traits_3.h>

namespace preentend_perception::spherical_grid_wrapping
{
namespace
{
using Kernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using Traits = CGAL::Search_traits_3<Kernel>;
using Search = CGAL::Orthogonal_k_neighbor_search<Traits>;
using Vector = Eigen::Vector3d;

Vector vector(const Point3 &point) {return {point[0], point[1], point[2]};}
Vector vector(const Kernel::Point_3 &point) {return {point.x(), point.y(), point.z()};}
Kernel::Point_3 cgal_point(const Vector &point) {return {point.x(), point.y(), point.z()};}
void check_shutdown()
{
  if (!rclcpp::ok()) {throw std::runtime_error("Spherical grid wrapping interrupted by ROS shutdown");}
}

double estimate_spacing(const std::vector<Kernel::Point_3> &points, const Search::Tree &tree)
{
  std::vector<double> spacing;
  const size_t stride = std::max<size_t>(1, (points.size() + 2047) / 2048);
  for (size_t i = 0; i < points.size(); i += stride) {
    check_shutdown();
    Search search(tree, points[i], 2);
    double distance = 0.;
    for (const auto &neighbor : search) {distance = std::max(distance, std::sqrt(neighbor.second));}
    if (std::isfinite(distance) && distance > 0.) {spacing.push_back(distance);}
  }
  if (spacing.empty()) {throw std::runtime_error("Could not estimate cloud spacing; set search_radius explicitly");}
  auto median = spacing.begin() + spacing.size() / 2;
  std::nth_element(spacing.begin(), median, spacing.end());
  return *median;
}

// First intersection of the inward-moving vertex with a sample's search ball.
// The swept segment query avoids missing samples between discrete radii. Return
// the sample's projection onto this ray, so angular connectivity never folds.
double first_contact(const Search::Tree &tree, const Vector &direction,
                     double previous, double next, double search_radius, double minimum_radius)
{
  const double middle = (previous + next) * .5;
  const double radius = search_radius + (previous - next) * .5;
  const CGAL::Fuzzy_sphere<Traits> region(cgal_point(direction * middle), radius, 0.);
  std::vector<Kernel::Point_3> candidates;
  tree.search(std::back_inserter(candidates), region);
  double best_entry = -1., best_projection = -1.;
  for (const auto &candidate : candidates) {
    const Vector point = vector(candidate);
    const double projection = point.dot(direction);
    if (projection <= minimum_radius) {continue;}
    const double perpendicular_squared = (point - projection * direction).squaredNorm();
    if (perpendicular_squared > search_radius * search_radius) {continue;}
    const double half_chord = std::sqrt(std::max(0., search_radius * search_radius - perpendicular_squared));
    const double entry = projection + half_chord, exit = projection - half_chord;
    if (entry < next || exit > previous) {continue;}
    const double first = std::min(entry, previous);
    if (first > best_entry || (first == best_entry && projection > best_projection)) {
      best_entry = first;
      best_projection = projection;
    }
  }
  return best_projection;
}
}  // namespace

TriangleMesh reconstruct(const std::vector<Point3> &points, const Settings &settings,
                         const rclcpp::Logger &logger)
{
  auto unique = points;
  for (const auto &point : unique) {
    if (!std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);})) {
      throw std::invalid_argument("Spherical grid wrapping requires finite XYZ points");
    }
  }
  std::sort(unique.begin(), unique.end());
  unique.erase(std::unique(unique.begin(), unique.end()), unique.end());
  if (unique.size() < 3) {throw std::invalid_argument("Spherical grid wrapping requires three distinct points");}
  Vector low = vector(unique.front()), high = low;
  for (const auto &point : unique) {
    low = low.cwiseMin(vector(point));
    high = high.cwiseMax(vector(point));
  }
  const Vector origin = low * .5 + high * .5;
  const double scale = (high - low).maxCoeff();
  if (!std::isfinite(scale) || scale <= 0.) {throw std::invalid_argument("Cloud has invalid spatial bounds");}
  // PCA and spatial searches use normalized local doubles, retaining detail
  // when the original cloud is small and far from the frame origin.
  Vector centroid = Vector::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (auto &point : unique) {
    const Vector p = (vector(point) - origin) / scale;
    point = {p.x(), p.y(), p.z()};
    centroid += p;
    covariance.noalias() += p * p.transpose();
  }
  centroid /= unique.size();
  covariance /= unique.size();
  covariance.noalias() -= centroid * centroid.transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(covariance);
  if (spectrum.info() != Eigen::Success || spectrum.eigenvalues()[1] <=
      1e-12 * spectrum.eigenvalues()[2]) {
    throw std::invalid_argument("Spherical grid wrapping requires noncollinear points");
  }
  auto canonical = [](Vector axis) {
    Eigen::Index largest;
    axis.cwiseAbs().maxCoeff(&largest);
    if (axis[largest] < 0.) {axis = -axis;}
    return axis;
  };
  const Vector z = canonical(spectrum.eigenvectors().col(settings.pca_axis));
  const Vector x = canonical(spectrum.eigenvectors().col((settings.pca_axis + 1) % 3));
  Eigen::Matrix3d basis;
  basis.col(0) = x;
  basis.col(1) = z.cross(x).normalized();
  basis.col(2) = z;
  Vector center = centroid + settings.center_offset / scale * z;
  if (!settings.sphere_center.empty()) {
    center = (Vector(settings.sphere_center.data()) - origin) / scale;
  }
  if (!center.allFinite() || center.norm() > 1e8) {
    throw std::invalid_argument("sphere_center/center_offset is too far from the cloud for stable contraction");
  }
  std::vector<Kernel::Point_3> samples;
  samples.reserve(unique.size());
  double farthest = 0.;
  for (const auto &point : unique) {
    const Vector p = vector(point) - center;
    farthest = std::max(farthest, p.norm());
    samples.push_back(cgal_point(p));
  }
  Search::Tree tree(samples.begin(), samples.end());
  tree.build();
  double search_radius = settings.search_radius / scale;
  if (settings.search_radius == 0.) {search_radius = 1.5 * estimate_spacing(samples, tree);}
  double step = settings.contraction_step == 0. ? search_radius * .5 : settings.contraction_step / scale;
  const double radius = settings.sphere_radius == 0. ? farthest + 2. * search_radius + step :
    settings.sphere_radius / scale;
  if (!std::isfinite(radius) || !std::isfinite(search_radius) || !std::isfinite(step) ||
      radius <= 0. || search_radius <= 0. || step <= 0. || radius > 1e8 || search_radius > 1e8) {
    throw std::invalid_argument("Sphere/search/step scales are invalid or too large relative to the cloud");
  }
  if (radius <= farthest) {throw std::invalid_argument("sphere_radius must enclose all input points from sphere_center");}
  step = std::min(step, radius);
  const double iterations = std::ceil(radius / step);
  if (!std::isfinite(iterations) || iterations > settings.max_iterations) {
    throw std::invalid_argument("Contraction exceeds algorithm.max_iterations; increase contraction_step or the budget");
  }
  auto grid = make_grid(settings.angular_resolution_deg, settings.max_vertices);
  if (static_cast<long double>(iterations) * grid.directions.size() > settings.max_queries) {
    throw std::invalid_argument("Contraction exceeds algorithm.max_queries; coarsen the angular grid or increase contraction_step");
  }
  for (auto &direction : grid.directions) {
    const Vector d = (basis * vector(direction)).normalized();
    direction = {d.x(), d.y(), d.z()};
  }
  RCLCPP_INFO(logger, "Spherical wrap: %zu grid vertices, radius=%.6g, search_radius=%.6g, step=%.6g m",
    grid.directions.size(), radius * scale, search_radius * scale, step * scale);
  enum class State {active, contact, guarded, miss};
  const size_t count = grid.directions.size();
  std::vector<State> states(count, State::active);
  std::vector<int> contact_iteration(count, -1);
  std::vector<double> radii(count, radius);
  const double minimum_radius = radius * 1e-12;
  uint64_t queries = 0;
  for (int iteration = 0; iteration < static_cast<int>(iterations); ++iteration) {
    check_shutdown();
    const double previous = std::max(0., radius - step * iteration);
    const double next = std::max(0., radius - step * (iteration + 1));
    bool active = false;
    // All contacts at this radius are found before applying neighbor stops.
    // Thus iteration results are independent of grid traversal order.
    for (size_t i = 0; i < count; ++i) {
      if (states[i] != State::active) {continue;}
      if ((++queries & 255) == 0) {check_shutdown();}
      const double hit = first_contact(tree, vector(grid.directions[i]), previous, next,
        search_radius, minimum_radius);
      if (hit > 0.) {
        states[i] = State::contact;
        radii[i] = hit;
        contact_iteration[i] = iteration;
      } else {
        radii[i] = next;
      }
    }
    for (size_t i = 0; i < count; ++i) {
      if (states[i] != State::active) {continue;}
      int neighbor_hit = std::numeric_limits<int>::max();
      for (const auto neighbor : grid.neighbors[i]) {
        if (contact_iteration[neighbor] >= 0) {
          neighbor_hit = std::min(neighbor_hit, contact_iteration[neighbor]);
        }
      }
      if (neighbor_hit != std::numeric_limits<int>::max() &&
          iteration - neighbor_hit >= settings.neighbor_stop_steps && next > minimum_radius) {
        states[i] = State::guarded;
      } else if (next <= minimum_radius) {
        states[i] = State::miss;
      } else {
        active = true;
      }
    }
    if (!active) {break;}
  }
  TriangleMesh surface;
  surface.vertices.reserve(count);
  size_t contacts = 0, guarded = 0;
  for (size_t i = 0; i < count; ++i) {
    const Vector p = (center + vector(grid.directions[i]) * radii[i]) * scale + origin;
    surface.vertices.push_back({p.x(), p.y(), p.z()});
    contacts += states[i] == State::contact;
    guarded += states[i] == State::guarded;
  }
  auto kept = [&](uint32_t i) {return states[i] == State::contact || states[i] == State::guarded;};
  for (const auto &face : grid.triangles) {
    if (kept(face[0]) && kept(face[1]) && kept(face[2])) {surface.triangles.push_back(face);}
  }
  RCLCPP_INFO(logger, "Spherical wrap: %zu contacts, %zu neighbor stops, %zu discarded rays, %lu queries",
    contacts, guarded, count - contacts - guarded, queries);
  if (contacts < 3 || surface.triangles.empty()) {
    throw std::runtime_error("Spherical wrapping found no triangulated external surface; adjust sphere_center, "
      "search_radius or angular_resolution_deg");
  }
  return validate_and_clean(surface, settings);
}
}  // namespace preentend_perception::spherical_grid_wrapping

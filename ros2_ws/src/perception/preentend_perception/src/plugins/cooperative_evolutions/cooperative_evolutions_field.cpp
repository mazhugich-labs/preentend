#include "cooperative_evolutions_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <CGAL/Orthogonal_k_neighbor_search.h>
#include <CGAL/Search_traits_3.h>
#include <CGAL/Search_traits_adapter.h>
#include <CGAL/jet_estimate_normals.h>
#include <CGAL/property_map.h>

namespace preentend_perception::cooperative
{
struct PointField::Impl
{
  using Entry = std::pair<Kernel::Point_3, size_t>;
  using Traits = CGAL::Search_traits_adapter<Entry, CGAL::First_of_pair_property_map<Entry>,
      CGAL::Search_traits_3<Kernel>>;
  using Search = CGAL::Orthogonal_k_neighbor_search<Traits>;
  Positions points;
  Positions normals;
  Search::Tree tree;
  int field_neighbors;
  double normal_weight;
  double spacing;

  std::vector<size_t> nearest(const Vec &query, int count) const
  {
    Search search(tree, point(query), std::min<size_t>(count, points.size()));
    std::vector<size_t> result;
    for (const auto &neighbor : search) {
      result.push_back(neighbor.first.second);
    }
    return result;
  }
};

PointField::PointField(const Positions &points, int normal_neighbors, int field_neighbors,
                     double normal_weight) : impl_(std::make_unique<Impl>())
{
  auto &f = *impl_;
  f.points = points;
  f.field_neighbors = field_neighbors;
  f.normal_weight = normal_weight;
  using Sample = std::pair<Kernel::Point_3, Kernel::Vector_3>;
  std::vector<Sample> samples;
  std::vector<Impl::Entry> entries;
  for (size_t i = 0; i < points.size(); ++i) {
    samples.emplace_back(point(points[i]), CGAL::NULL_VECTOR);
    entries.emplace_back(point(points[i]), i);
  }
  // Quadratic jet fitting estimates direction only; no orientation propagation.
  CGAL::jet_estimate_normals<CGAL::Sequential_tag>(samples,
    std::min<size_t>(normal_neighbors, points.size() - 1),
    CGAL::parameters::point_map(CGAL::First_of_pair_property_map<Sample>())
    .normal_map(CGAL::Second_of_pair_property_map<Sample>()).degree_fitting(2));
  for (const auto &sample : samples) {
    Vec n(sample.second.x(), sample.second.y(), sample.second.z());
    if (!n.allFinite() || n.norm() < 1e-12) {
      throw std::runtime_error("Jet normal estimation failed; check point sampling/neighborhood size");
    }
    f.normals.push_back(n.normalized());
  }
  f.tree.insert(entries.begin(), entries.end());
  f.tree.build();
  std::vector<double> spacings;
  // Bound the density-estimation cost while using deterministic samples.
  const size_t stride = std::max<size_t>(1, points.size() / 4096);
  for (size_t i = 0; i < points.size(); i += stride) {
    const auto near = f.nearest(points[i], 2);
    spacings.push_back((points[i] - points[near.back()]).norm());
  }
  auto middle = spacings.begin() + spacings.size() / 2;
  std::nth_element(spacings.begin(), middle, spacings.end());
  f.spacing = *middle;
}
PointField::~PointField() = default;

double PointField::distance(const Vec &query) const
{
  const auto &f = *impl_;
  const auto near = f.nearest(query, f.field_neighbors);
  const double nearest_squared = (query - f.points[near.front()]).squaredNorm();
  if (nearest_squared < 1e-24) {
    return 0.;  // Continuous limit at a sample; avoid a singular weight.
  }
  double sum = 0., weights = 0.;
  for (const auto i : near) {
    const Vec delta = query - f.points[i];
    // Scaling all inverse-square weights by the nearest distance avoids overflow.
    const double weight = nearest_squared / delta.squaredNorm();
    sum += weight * std::max(f.normal_weight * delta.norm(), std::abs(f.normals[i].dot(delta)));
    weights += weight;
  }
  return sum / weights;
}

double PointField::nearest_distance(const Vec &query) const
{
  return (query - impl_->points[impl_->nearest(query, 1).front()]).norm();
}

Vec PointField::segment_target(const Vec &outer, const Vec &inner, int neighbors) const
{
  // Eq. 9 is a one-dimensional constrained least-squares problem. Bind the K
  // samples closest to the segment, not just its midpoint (important for layers).
  const Vec direction = outer - inner;
  const double length2 = direction.squaredNorm();
  if (length2 < 1e-24) {
    return (outer + inner) * .5;
  }
  const Vec midpoint = (outer + inner) * .5;
  // Every point whose segment distance can beat the current K-th candidate is
  // within distance sqrt(best_distance2) + segment_length/2 of the midpoint.
  // Grow a KNN query until that bound proves the selection complete.
  size_t count = std::min<size_t>(std::max(2 * neighbors, 8), impl_->points.size());
  std::vector<std::pair<double, size_t>> candidates;
  while (true) {
    const auto near = impl_->nearest(midpoint, count);
    candidates.clear();
    for (const auto i : near) {
      const Vec delta = impl_->points[i] - inner;
      const double u = std::clamp(delta.dot(direction) / length2, 0., 1.);
      candidates.emplace_back((delta - u * direction).squaredNorm(), i);
    }
    std::sort(candidates.begin(), candidates.end());
    const size_t used = std::min<size_t>(neighbors, candidates.size());
    const double bound = std::sqrt(candidates[used - 1].first) + .5 * std::sqrt(length2);
    if (count == impl_->points.size() ||
        (impl_->points[near.back()] - midpoint).norm() > bound) {
      candidates.resize(used);
      break;
    }
    count = std::min(2 * count, impl_->points.size());
  }
  double mean_projection = 0.;
  for (const auto &[distance2, i] : candidates) {
    (void)distance2;
    mean_projection += (impl_->points[i] - inner).dot(direction) / length2;
  }
  return inner + std::clamp(mean_projection / candidates.size(), 0., 1.) * direction;
}
double PointField::spacing() const {return impl_->spacing;}
}  // namespace preentend_perception::cooperative

#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <CGAL/Orthogonal_k_neighbor_search.h>
#include <CGAL/Search_traits_3.h>
#include <CGAL/boost/graph/iterator.h>

namespace preentend_perception::morphological_shrink_wrap
{
TriangleMesh fit(TriangleMesh surface, const std::vector<Point3> &points,
                 const Settings &settings, const rclcpp::Logger &logger)
{
  using Search = CGAL::Orthogonal_k_neighbor_search<CGAL::Search_traits_3<Kernel>>;
  std::vector<Kernel::Point_3> samples;
  for (const auto &p : points) {samples.emplace_back(p[0], p[1], p[2]);}
  Search::Tree tree(samples.begin(), samples.end());
  tree.build();
  auto mesh = to_mesh(surface);
  const double step_limit = settings.voxel_size * settings.projection_step_limit;
  for (int iteration = 0; iteration < settings.projection_iterations; ++iteration) {
    if (!rclcpp::ok()) {throw std::runtime_error("Morphological shrink wrap interrupted");}
    std::vector<Kernel::Point_3> old(mesh.num_vertices()), projected(old.size()), target(old.size());
    for (const auto v : mesh.vertices()) {
      const auto &p = mesh.point(v);
      old[v.idx()] = p;
      const auto nearest = Search(tree, p, 1).begin()->first;
      auto delta = (nearest - p) * settings.projection_relaxation;
      const double length = std::sqrt(delta.squared_length());
      if (length > step_limit) {delta = delta * (step_limit / length);}
      projected[v.idx()] = p + delta;
    }
    // Jacobi one-ring Laplacian averaging, as in the paper's Algorithm 5.
    for (const auto v : mesh.vertices()) {
      Kernel::Vector_3 sum(0., 0., 0.);
      size_t count = 0;
      for (const auto neighbor : CGAL::vertices_around_target(mesh.halfedge(v), mesh)) {
        sum = sum + (projected[neighbor.idx()] - CGAL::ORIGIN);
        ++count;
      }
      const auto average = CGAL::ORIGIN + sum / static_cast<double>(count);
      auto delta = (projected[v.idx()] - old[v.idx()]) +
        (average - projected[v.idx()]) * settings.smoothing_relaxation;
      const double length = std::sqrt(delta.squared_length());
      if (length > step_limit) {delta = delta * (step_limit / length);}
      target[v.idx()] = old[v.idx()] + delta;
    }
    bool accepted = false;
    double fraction = 1.;
    for (int trial = 0; trial < 12; ++trial, fraction *= .5) {
      for (const auto v : mesh.vertices()) {
        mesh.point(v) = old[v.idx()] + (target[v.idx()] - old[v.idx()]) * fraction;
      }
      bool flipped = false;
      for (const auto f : mesh.faces()) {
        const auto h = mesh.halfedge(f);
        const auto a = mesh.source(h), b = mesh.target(h), c = mesh.target(mesh.next(h));
        const auto before = CGAL::cross_product(old[b.idx()] - old[a.idx()], old[c.idx()] - old[a.idx()]);
        const auto after = CGAL::cross_product(mesh.point(b) - mesh.point(a), mesh.point(c) - mesh.point(a));
        if (before * after <= 0. || after.squared_length() < 1e-8 * before.squared_length()) {
          flipped = true;
          break;
        }
      }
      if (!flipped && validate_mesh(mesh, settings.require_genus_zero)) {
        accepted = true;
        break;
      }
    }
    if (!accepted) {
      for (const auto v : mesh.vertices()) {mesh.point(v) = old[v.idx()];}
      RCLCPP_WARN(logger, "Projection stopped at iteration %d to preserve mesh validity", iteration);
      break;
    }
  }
  if (settings.remeshing_iterations > 0) {
    const double edge = settings.target_edge_length > 0. ?
      settings.target_edge_length : 2. * settings.voxel_size;
    remesh(mesh, edge, settings.remeshing_iterations, settings.max_vertices);
  }
  if (mesh.number_of_vertices() > settings.max_vertices ||
      !validate_mesh(mesh, settings.require_genus_zero)) {
    throw std::runtime_error("Final morphological wrap failed mesh validity or vertex budget checks");
  }
  return from_mesh(mesh);
}
}  // namespace preentend_perception::morphological_shrink_wrap

#include "cooperative_evolutions_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/Eigenvalues>
#include <pluginlib/class_list_macros.hpp>

namespace preentend_perception
{
namespace ce = cooperative;

// Lu & Liu, Surface reconstruction via cooperative evolutions, CAGD 77 (2020),
// 101831, doi:10.1016/j.cagd.2020.101831. See docs/cooperative_evolutions.md for
// equations, discretization choices, initialization assumptions and limitations.
class CooperativeEvolutions : public SurfaceReconstruction
{
public:
  void configure(rclcpp::Node &node, const std::string &prefix) override
  {
    logger_ = node.get_logger();
    auto positive = [&](const std::string &name, double value, bool allow_zero = false) {
      const auto key = prefix + "." + name;
      const double result = node.declare_parameter<double>(key, value);
      if (!std::isfinite(result) || (allow_zero ? result < 0. : result <= 0.)) {
        throw std::invalid_argument(key + " must be " + (allow_zero ? "nonnegative" : "positive") + " finite");
      }
      return result;
    };
    auto integer = [&](const std::string &name, int value, int minimum, int maximum) {
      const auto key = prefix + "." + name;
      const int result = node.declare_parameter<int>(key, value);
      if (result < minimum || result > maximum) {
        throw std::invalid_argument(key + " must be in [" + std::to_string(minimum) + ", " +
          std::to_string(maximum) + "]");
      }
      return result;
    };
    normal_neighbors_ = integer("normal_neighbors", 24, 6, 100000);
    field_neighbors_ = integer("field_neighbors", 3, 1, 100000);
    target_neighbors_ = integer("target_neighbors", 12, 1, 100000);
    normal_weight_ = positive("normal_distance_weight", .7);
    repulsion_ = positive("repulsion_factor", 2.);
    beta_ = positive("distance_factor", 1.);
    epsilon_initial_ = positive("epsilon_initial", 0., true);
    epsilon_min_ = positive("epsilon_min", 0., true);
    decay_ = positive("epsilon_decay", .5);
    edge_factor_ = positive("edge_length_factor", 2.);
    min_edge_ = positive("min_edge_length", 0., true);
    wf_ = positive("force_weight", .2);
    wp_ = positive("preserve_weight", .8, true);
    ws_inner_ = positive("inner_smoothness_weight", .1, true);
    ws_outer_ = positive("outer_smoothness_weight", .2, true);
    wt_ = positive("target_weight", 1.);
    ws_final_ = positive("final_smoothness_weight", .05, true);
    seed_radius_ = positive("seed_radius", 0., true);
    outer_scale_ = positive("outer_radius_scale", 1.25);
    tolerance_ = positive("convergence_tolerance", .02);
    max_outer_ = integer("max_outer_iterations", 16, 1, 1000);
    max_inner_ = integer("max_inner_iterations", 200, 1, 100000);
    remesh_iterations_ = integer("remeshing_iterations", 1, 1, 10);
    max_vertices_ = integer("max_vertices", 100000, 66, 10000000);
    seed_ = node.declare_parameter<std::vector<double>>(prefix + ".seed_center", std::vector<double>{});
    if ((!seed_.empty() && seed_.size() != 3) ||
        !std::all_of(seed_.begin(), seed_.end(), [](double v) {return std::isfinite(v);})) {
      throw std::invalid_argument(prefix + ".seed_center must be empty (automatic) or three finite coordinates");
    }
    if (normal_weight_ > 1. || decay_ >= 1. || repulsion_ < 1. || outer_scale_ <= 1. ||
        tolerance_ >= 1. || (epsilon_initial_ > 0. && epsilon_min_ > epsilon_initial_)) {
      throw std::invalid_argument("Cooperative evolution requires normal_distance_weight <= 1, "
        "epsilon_decay < 1, repulsion_factor >= 1, outer_radius_scale > 1, "
        "convergence_tolerance < 1, and epsilon_min <= epsilon_initial (when both explicit)");
    }
  }

  TriangleMesh reconstruct(const std::vector<Point3> &input) override
  {
    auto unique = input;
    for (const auto &p : unique) {
      if (!std::all_of(p.begin(), p.end(), [](double v) {return std::isfinite(v);})) {
        throw std::invalid_argument("Cooperative evolutions requires finite XYZ points");
      }
    }
    std::sort(unique.begin(), unique.end());
    unique.erase(std::unique(unique.begin(), unique.end()), unique.end());
    if (unique.size() < 6) {
      throw std::invalid_argument("Cooperative evolutions requires at least six distinct points of a closed 3D surface");
    }
    ce::Vec low(unique.front().data()), high = low;
    for (const auto &p : unique) {
      low = low.cwiseMin(ce::Vec(p.data()));
      high = high.cwiseMax(ce::Vec(p.data()));
    }
    const ce::Vec center = (low + high) * .5;
    const double scale = (high - low).norm();
    if (!std::isfinite(scale) || scale < 1e-12 || !center.allFinite()) {
      throw std::invalid_argument("Degenerate or excessively large point cloud bounds");
    }
    // Work in a unit bounding-box diagonal for stable distance and matrix scales.
    ce::Positions points;
    ce::Vec mean = ce::Vec::Zero();
    for (const auto &p : unique) {
      points.emplace_back((ce::Vec(p.data()) - center) / scale);
      mean += points.back();
    }
    mean /= points.size();
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto &p : points) {
      covariance += (p - mean) * (p - mean).transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(covariance);
    if (eigensolver.info() != Eigen::Success ||
        eigensolver.eigenvalues()[0] < eigensolver.eigenvalues()[2] * 1e-10) {
      throw std::invalid_argument("Cooperative evolutions requires a closed 3D shape; planar/collinear input is unsupported");
    }
    ce::PointField field(points, normal_neighbors_, field_neighbors_, normal_weight_);
    const double spacing = field.spacing();
    const double epsilon_min = epsilon_min_ > 0. ? epsilon_min_ / scale : .5 * spacing;
    double epsilon = epsilon_initial_ > 0. ? epsilon_initial_ / scale : std::max(.15, 2. * epsilon_min);
    const double min_edge = min_edge_ > 0. ? min_edge_ / scale : spacing;
    if (epsilon_min > epsilon || epsilon_min < 1e-8 || min_edge < 1e-8) {
      throw std::invalid_argument("Invalid resolved epsilon/edge lengths; check cloud units and algorithm parameters");
    }
    ce::Vec seed = ce::Vec::Zero();
    if (!seed_.empty()) {
      seed = (ce::Vec(seed_.data()) - center) / scale;
    }
    const double clearance = field.nearest_distance(seed);
    const double radius = seed_radius_ > 0. ? seed_radius_ / scale : std::min(.05, .25 * clearance);
    if (radius < 1e-8 || radius >= clearance) {
      throw std::invalid_argument("Interior seed sphere touches the point cloud; specify seed_center/seed_radius inside the object");
    }
    ce::Mesh inner = ce::sphere(seed, radius);
    ce::Mesh outer = ce::sphere(ce::Vec::Zero(), .5 * outer_scale_);
    if (!ce::nested(inner, outer, true)) {
      throw std::invalid_argument("Interior seed sphere must be inside the initial enclosing sphere");
    }
    // Also verify that the polygonal outer sphere contains every input sample.
    {
      ce::FrontQuery enclosing(outer);
      for (const auto &p : points) {
        if (!enclosing.inside(p)) {
          throw std::invalid_argument("Initial outer mesh does not enclose all points; increase outer_radius_scale");
        }
      }
    }
    double beta = beta_, smoothness_scale = 1.;
    bool complete = false;
    for (int stage = 0; stage < max_outer_; ++stage) {
      if (!rclcpp::ok()) {
        throw std::runtime_error("Cooperative evolution interrupted by ROS shutdown");
      }
      const double edge = std::max(min_edge, edge_factor_ * epsilon);
      const bool inner_converged = evolve(inner, outer, field, true, epsilon, edge, beta,
        ws_inner_ * smoothness_scale);
      const bool outer_converged = evolve(outer, inner, field, false, epsilon, edge, beta,
        ws_outer_ * smoothness_scale);
      ce::FrontQuery inside(inner);
      ce::FrontQuery outside(outer);
      double gap = 0.;
      size_t crossings = 0;
      for (const auto &p : ce::positions(outer)) {
        const auto q = inside.closest(p);
        gap += (p - q).norm();
        // Exclude the endpoint on the inner front from intersection testing.
        if (inside.crosses(p, q + 1e-6 * (p - q)) ||
            outside.crosses(p + 1e-6 * (q - p), q)) {
          ++crossings;
        }
      }
      gap /= outer.number_of_vertices();
      RCLCPP_INFO(logger_, "Cooperative stage %d: epsilon=%.6g m, mean front gap=%.6g m, vertices=%zu/%zu",
        stage + 1, epsilon * scale, gap * scale,
        static_cast<size_t>(inner.number_of_vertices()), static_cast<size_t>(outer.number_of_vertices()));
      if (epsilon <= epsilon_min * (1. + 1e-10)) {
        if (inner_converged && outer_converged && crossings == 0 && gap <= 3. * repulsion_ * epsilon) {
          complete = true;
          break;
        }
        // Section 5: when fronts remain incompatible, reduce point blocking and
        // smoothness and continue cooperative evolution at the final threshold.
        beta *= .8;
        smoothness_scale *= .8;
      } else {
        epsilon = std::max(epsilon_min, epsilon * decay_);
      }
    }
    if (!complete) {
      throw std::runtime_error("Cooperative fronts did not converge within the iteration budget; check interior seed, "
        "increase max_inner_iterations/max_outer_iterations, or use a coarser epsilon_min");
    }
    ce::Positions targets;
    {
      ce::FrontQuery inside(inner);
      for (const auto &p : ce::positions(outer)) {
        targets.push_back(field.segment_target(p, inside.closest(p), target_neighbors_));
      }
    }
    const auto fitted = ce::fit(outer, targets, wt_, 0., ws_final_);
    ce::Mesh result = outer;
    ce::set_positions(result, fitted);
    // Central fitting preserves the outer topology. Backtrack smoothing/target
    // displacement if necessary; never write a folded or self-intersecting mesh.
    if (!ce::valid(result)) {
      const auto old = ce::positions(outer);
      bool accepted = false;
      for (double step = .5; step >= 1. / 256.; step *= .5) {
        ce::Positions candidate;
        for (size_t i = 0; i < old.size(); ++i) {
          candidate.push_back(old[i] + step * (fitted[i] - old[i]));
        }
        ce::set_positions(result, candidate);
        if (ce::valid(result)) {
          accepted = true;
          break;
        }
      }
      if (!accepted) {
        throw std::runtime_error("Central surface fitting could not produce a valid closed mesh");
      }
    }
    return ce::output(result, center, scale);
  }

private:
  bool evolve(ce::Mesh &front, const ce::Mesh &opposite, const ce::PointField &field,
              bool inner, double epsilon, double edge, double beta, double smoothness)
  {
    ce::FrontQuery other(opposite);
    int stable = 0;
    for (int iteration = 0; iteration < max_inner_; ++iteration) {
      if (!rclcpp::ok()) {
        throw std::runtime_error("Cooperative evolution interrupted by ROS shutdown");
      }
      const auto old = ce::positions(front), normals = ce::normals(front);
      ce::Positions targets;
      double mean_force = 0.;
      for (size_t i = 0; i < old.size(); ++i) {
        // Eq. 3: mutual repulsion is part of the mixed field, not a normal
        // orientation inferred from the cloud. Inner grows, outer shrinks.
        const double distance = std::min(other.distance(old[i]) / repulsion_, field.distance(old[i]) / beta);
        const double force = std::max(0., distance - epsilon);
        targets.push_back(old[i] + (inner ? 1. : -1.) * force * normals[i]);
        mean_force += force;
      }
      mean_force /= old.size();
      const auto solved = ce::fit(front, targets, wf_, wp_, smoothness);
      ce::Positions delta;
      double mean_step = 0.;
      for (size_t i = 0; i < old.size(); ++i) {
        ce::Vec step = solved[i] - old[i];
        const double limit = std::min(.3 * edge, .25 * other.distance(old[i]));
        if (step.norm() > limit) {
          step *= limit / step.norm();
        }
        mean_step += step.norm();
        delta.push_back(step);
      }
      mean_step /= old.size();
      bool accepted = false;
      double accepted_fraction = 0.;
      for (double fraction = 1.; fraction >= 1. / 128.; fraction *= .5) {
        ce::Positions next;
        bool crossing = false;
        for (size_t i = 0; i < old.size(); ++i) {
          next.push_back(old[i] + fraction * delta[i]);
          crossing = crossing || other.crosses(old[i], next.back());
        }
        if (crossing) {
          continue;
        }
        ce::Mesh candidate = front;
        ce::set_positions(candidate, next);
        if (ce::repair(candidate) && ce::nested(candidate, opposite, inner)) {
          front = std::move(candidate);
          accepted = true;
          accepted_fraction = fraction;
          break;
        }
      }
      if (!accepted) {
        return false;
      }
      ce::Mesh refined = front;
      ce::remesh(refined, edge, remesh_iterations_, max_vertices_);
      if (ce::repair(refined) && ce::nested(refined, opposite, inner)) {
        front = std::move(refined);
      }
      // Force equilibria include Laplacian energy; convergence is measured by
      // both small driving force and stable geometry rather than D_P alone,
      // which cannot reach zero in missing-data regions.
      if (mean_force <= tolerance_ * epsilon ||
          (accepted_fraction == 1. && mean_step <= tolerance_ * epsilon * .1)) {
        if (++stable >= 3) {
          return true;
        }
      } else {
        stable = 0;
      }
    }
    return false;
  }

  rclcpp::Logger logger_{rclcpp::get_logger("cooperative_evolutions")};
  int normal_neighbors_, field_neighbors_, target_neighbors_, max_outer_, max_inner_;
  int remesh_iterations_, max_vertices_;
  double normal_weight_, repulsion_, beta_, epsilon_initial_, epsilon_min_, decay_;
  double edge_factor_, min_edge_, wf_, wp_, ws_inner_, ws_outer_, wt_, ws_final_;
  double seed_radius_, outer_scale_, tolerance_;
  std::vector<double> seed_;
};
}  // namespace preentend_perception

PLUGINLIB_EXPORT_CLASS(preentend_perception::CooperativeEvolutions, preentend_perception::SurfaceReconstruction)

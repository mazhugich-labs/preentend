#include "morphological_shrink_wrap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <Eigen/Eigenvalues>
#include <pluginlib/class_list_macros.hpp>

namespace preentend_perception
{
class MorphologicalShrinkWrap : public SurfaceReconstruction
{
public:
  void configure(rclcpp::Node &node, const std::string &prefix) override
  {
    auto length = [&](const char *name, double initial, bool allow_zero = false) {
      const auto key = prefix + "." + name;
      const double value = node.declare_parameter<double>(key, initial);
      if (!std::isfinite(value) || (allow_zero ? value < 0. : value <= 0.)) {
        throw std::invalid_argument(key + " must be a finite " +
          (allow_zero ? "nonnegative" : "positive") + " number");
      }
      return value;
    };
    auto integer = [&](const char *name, int64_t initial, int64_t minimum, int64_t maximum) {
      const auto key = prefix + "." + name;
      const auto value = node.declare_parameter<int64_t>(key, initial);
      if (value < minimum || value > maximum) {
        throw std::invalid_argument(key + " must be in [" + std::to_string(minimum) +
          ", " + std::to_string(maximum) + "]");
      }
      return value;
    };
    settings_.voxel_size = length("voxel_size", 0., true);
    settings_.grid_resolution = integer("grid_resolution", 96, 8, 1024);
    settings_.topological_sphere_level = integer("topological_sphere_level", 15, 0, 1024);
    settings_.winding_threshold = length("winding_threshold", .5);
    settings_.winding_opening_angle = length("winding_opening_angle", .25, true);
    settings_.require_genus_zero = node.declare_parameter<bool>(prefix + ".require_genus_zero", true);
    settings_.projection_iterations = integer("projection_iterations", 5, 0, 1000);
    settings_.projection_relaxation = length("projection_relaxation", .5);
    settings_.smoothing_relaxation = length("smoothing_relaxation", .2, true);
    settings_.projection_step_limit = length("projection_step_limit", 1.);
    settings_.remeshing_iterations = integer("remeshing_iterations", 0, 0, 10);
    settings_.target_edge_length = length("target_edge_length", 0., true);
    settings_.max_grid_voxels = integer("max_grid_voxels", 16777216, 512, INT64_MAX);
    settings_.max_vertices = integer("max_vertices", 250000, 32, INT32_MAX);
    if (settings_.winding_threshold >= 1. || settings_.winding_opening_angle > .5 ||
        settings_.projection_relaxation > 1. || settings_.smoothing_relaxation > 1.) {
      throw std::invalid_argument("Winding threshold must be < 1, opening angle <= 0.5, "
        "and projection/smoothing relaxations <= 1");
    }
    logger_ = node.get_logger();
  }

  TriangleMesh reconstruct(const std::vector<Point3> &points) override
  {
    auto unique = points;
    for (const auto &point : unique) {
      for (const double value : point) {
        if (!std::isfinite(value)) {
          throw std::invalid_argument("Morphological shrink wrap requires finite XYZ points");
        }
      }
    }
    std::sort(unique.begin(), unique.end());
    unique.erase(std::unique(unique.begin(), unique.end()), unique.end());
    if (unique.size() < 4 || unique.size() > static_cast<size_t>(INT32_MAX)) {
      throw std::invalid_argument("Morphological shrink wrap requires 4 to INT32_MAX distinct points");
    }
    Point3 low = unique.front(), high = low, origin{};
    for (const auto &point : unique) {
      for (size_t axis = 0; axis < 3; ++axis) {
        low[axis] = std::min(low[axis], point[axis]);
        high[axis] = std::max(high[axis], point[axis]);
      }
    }
    double extent = 0.;
    for (size_t axis = 0; axis < 3; ++axis) {
      origin[axis] = low[axis] * .5 + high[axis] * .5;
      extent = std::max(extent, high[axis] - low[axis]);
    }
    if (!std::isfinite(extent) || extent <= 0.) {
      throw std::invalid_argument("Point cloud has invalid spatial bounds");
    }
    auto settings = settings_;
    if (settings.voxel_size == 0.) {
      settings.voxel_size = extent / settings.grid_resolution;
    }
    const float band = static_cast<float>(3. * settings.voxel_size);
    const double step = settings.voxel_size * settings.projection_step_limit;
    if (!std::isfinite(band) || band <= 0.f || !std::isfinite(step) || step <= 0. ||
        extent > std::numeric_limits<float>::max() / 4.) {
      throw std::invalid_argument("Cloud scale/voxel_size/projection_step_limit exceeds OpenVDB numeric range");
    }
    // Bound the entire dilated domain before Delaunay triangulation/allocation.
    long double domain = 1.;
    for (size_t axis = 0; axis < 3; ++axis) {
      const double cells = std::ceil((high[axis] - low[axis]) / settings.voxel_size) +
        2. * settings.topological_sphere_level + 16.;
      if (!std::isfinite(cells) || cells >= INT32_MAX) {
        throw std::invalid_argument("Cloud/voxel_size exceeds OpenVDB coordinate range");
      }
      domain *= cells;
    }
    if (domain > settings.max_grid_voxels) {
      throw std::invalid_argument("Dilated grid exceeds algorithm.max_grid_voxels; increase "
        "voxel_size, reduce grid_resolution/topological_sphere_level, or raise the budget");
    }
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (auto &point : unique) {
      for (size_t axis = 0; axis < 3; ++axis) {point[axis] -= origin[axis];}
      const Eigen::Vector3d p(point[0] / extent, point[1] / extent, point[2] / extent);
      mean += p;
      covariance.noalias() += p * p.transpose();
    }
    mean /= unique.size();
    covariance /= unique.size();
    covariance.noalias() -= mean * mean.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(covariance);
    if (spectrum.info() != Eigen::Success || spectrum.eigenvalues()[0] <=
        1e-12 * spectrum.eigenvalues()[2]) {
      throw std::invalid_argument("Morphological shrink wrap requires a nonplanar 3D point cloud");
    }
    const auto local_surface = morphological_shrink_wrap::triangulate(unique);
    RCLCPP_INFO(logger_, "Morphological wrap: %zu points, %zu local triangles, voxel_size=%.6g, sphere level=%d",
      unique.size(), local_surface.triangles.size(), settings.voxel_size, settings.topological_sphere_level);
    auto result = morphological_shrink_wrap::wrap(unique, local_surface, settings, logger_);
    result = morphological_shrink_wrap::fit(std::move(result), unique, settings, logger_);
    for (auto &point : result.vertices) {
      for (size_t axis = 0; axis < 3; ++axis) {point[axis] += origin[axis];}
    }
    return result;
  }

private:
  morphological_shrink_wrap::Settings settings_;
  rclcpp::Logger logger_ = rclcpp::get_logger("morphological_shrink_wrap");
};
}  // namespace preentend_perception

PLUGINLIB_EXPORT_CLASS(preentend_perception::MorphologicalShrinkWrap,
                      preentend_perception::SurfaceReconstruction)

#include "spherical_grid_wrapping.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pluginlib/class_list_macros.hpp>

namespace preentend_perception
{
class SphericalGridWrapping : public SurfaceReconstruction
{
public:
  void configure(rclcpp::Node &node, const std::string &prefix) override
  {
    auto number = [&](const char *name, double initial, bool nonnegative = true) {
      const auto key = prefix + "." + name;
      const auto value = node.declare_parameter<double>(key, initial);
      if (!std::isfinite(value) || (nonnegative && value < 0.)) {
        throw std::invalid_argument(key + " must be finite" + (nonnegative ? " and nonnegative" : ""));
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
    settings_.angular_resolution_deg = number("angular_resolution_deg", 5.);
    if (settings_.angular_resolution_deg <= 0. || settings_.angular_resolution_deg > 90.) {
      throw std::invalid_argument(prefix + ".angular_resolution_deg must be in (0, 90]");
    }
    settings_.sphere_center = node.declare_parameter<std::vector<double>>(
      prefix + ".sphere_center", std::vector<double>{});
    if ((!settings_.sphere_center.empty() && settings_.sphere_center.size() != 3) ||
        std::any_of(settings_.sphere_center.begin(), settings_.sphere_center.end(),
          [](double value) {return !std::isfinite(value);})) {
      throw std::invalid_argument(prefix + ".sphere_center must be empty or three finite coordinates");
    }
    settings_.center_offset = number("center_offset", 0., false);
    if (!settings_.sphere_center.empty() && settings_.center_offset != 0.) {
      throw std::invalid_argument("Specify either sphere_center or center_offset, not both");
    }
    settings_.pca_axis = integer("pca_axis", 0, 0, 2);
    settings_.sphere_radius = number("sphere_radius", 0.);
    settings_.search_radius = number("search_radius", 0.);
    settings_.contraction_step = number("contraction_step", 0.);
    settings_.neighbor_stop_steps = integer("neighbor_stop_steps", 2, 0, 1000000);
    settings_.max_iterations = integer("max_iterations", 10000, 1, 1000000);
    settings_.max_queries = integer("max_queries", 20000000, 1, INT64_MAX);
    settings_.max_vertices = integer("max_vertices", 250000, 6, INT32_MAX);
    settings_.require_closed = node.declare_parameter<bool>(prefix + ".require_closed", false);
    settings_.keep_largest_component = node.declare_parameter<bool>(prefix + ".keep_largest_component", false);
    // Validate the grid budget without allocating its vertices.
    const long double rings = std::ceil(180. / settings_.angular_resolution_deg) - 1.;
    const long double columns = std::ceil(360. / settings_.angular_resolution_deg);
    if (rings * columns + 2. > settings_.max_vertices) {
      throw std::invalid_argument("Spherical grid exceeds algorithm.max_vertices; increase angular_resolution_deg");
    }
    logger_ = node.get_logger();
  }

  TriangleMesh reconstruct(const std::vector<Point3> &points) override
  {
    return spherical_grid_wrapping::reconstruct(points, settings_, logger_);
  }

private:
  spherical_grid_wrapping::Settings settings_;
  rclcpp::Logger logger_ = rclcpp::get_logger("spherical_grid_wrapping");
};
}  // namespace preentend_perception

PLUGINLIB_EXPORT_CLASS(preentend_perception::SphericalGridWrapping,
                      preentend_perception::SurfaceReconstruction)

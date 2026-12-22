#ifndef PREENTEND_PERCEPTION__SURFACE_RECONSTRUCTION_HPP_
#define PREENTEND_PERCEPTION__SURFACE_RECONSTRUCTION_HPP_

#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>

namespace preentend_perception
{
using Point3 = std::array<double, 3>;

struct TriangleMesh
{
  std::vector<Point3> vertices;
  std::vector<std::array<uint32_t, 3>> triangles;
};

// Algorithm plugins own only reconstruction. The service handles input PCDs,
// finite-point filtering, output validation, and atomic publication of mesh.ply.
class SurfaceReconstruction
{
public:
  virtual ~SurfaceReconstruction() = default;

  // Called once after loading. Declare/read algorithm-specific ROS parameters
  // below parameter_namespace. Configuration remains fixed until node restart.
  virtual void configure(rclcpp::Node &node, const std::string &parameter_namespace) = 0;

  // Coordinates use the input cloud frame and metres. Faces reference vertices
  // by zero-based index. Throw std::exception on reconstruction failure.
  virtual TriangleMesh reconstruct(const std::vector<Point3> &points) = 0;
};
}  // namespace preentend_perception

#endif  // PREENTEND_PERCEPTION__SURFACE_RECONSTRUCTION_HPP_

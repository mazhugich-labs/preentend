#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <pcl/common/io.h>
#include <pcl/common/point_tests.h>
#include <pcl/features/normal_3d.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "preentend_perception/srv/estimate_normals.hpp"

class EstimateNormalsNode : public rclcpp::Node
{
public:
  using Service = preentend_perception::srv::EstimateNormals;

  EstimateNormalsNode() : Node("estimate_normals")
  {
    const auto k = declare_parameter<int64_t>("k_neighbors", 20);
    if (k < 3 || k > std::numeric_limits<int>::max()) {
      throw std::invalid_argument("k_neighbors must be at least 3 and fit in an int");
    }
    k_neighbors_ = static_cast<int>(k);
    service_ = create_service<Service>(
      "estimate_normals",
      [this](const std::shared_ptr<Service::Request> request,
        std::shared_ptr<Service::Response> response) {process(*request, *response);});
  }

private:
  static std::string validate(const sensor_msgs::msg::PointCloud2 & cloud)
  {
    if (cloud.width == 0 || cloud.height == 0 || cloud.point_step == 0 ||
      cloud.is_bigendian ||
      static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
      static_cast<uint64_t>(cloud.row_step) * cloud.height != cloud.data.size())
    {
      return "Cloud must be nonempty, little-endian, and have a valid data layout";
    }
    for (const auto & field : cloud.fields) {
      if (field.name == "normal_x" || field.name == "normal_y" ||
        field.name == "normal_z" || field.name == "curvature")
      {
        return "Cloud already has normal or curvature fields";
      }
    }
    for (const auto & name : {"x", "y", "z"}) {
      bool found = false;
      for (const auto & field : cloud.fields) {
        if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
          field.count == 1 && static_cast<uint64_t>(field.offset) + sizeof(float) <= cloud.point_step)
        {
          found = true;
          break;
        }
      }
      if (!found) {
        return "Cloud must contain float32 x, y, and z fields";
      }
    }
    return {};
  }

  void process(const Service::Request & request, Service::Response & response) const
  {
    response.message = validate(request.cloud);
    if (!response.message.empty()) {
      return;
    }
    try {
      pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::fromROSMsg(request.cloud, *points);
      size_t finite_points = 0;
      double center_x = 0.0;
      double center_y = 0.0;
      double center_z = 0.0;
      for (const auto & point : *points) {
        if (pcl::isFinite(point)) {
          ++finite_points;
          center_x += point.x;
          center_y += point.y;
          center_z += point.z;
        }
      }
      if (finite_points < 3) {
        response.message = "At least three finite points are required";
        return;
      }
      center_x /= finite_points;
      center_y /= finite_points;
      center_z /= finite_points;
      // Never trust is_dense from a publisher: PCL must skip non-finite points.
      points->is_dense = false;
      pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
      estimator.setInputCloud(points);
      estimator.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(
          new pcl::search::KdTree<pcl::PointXYZ>));
      estimator.setKSearch(k_neighbors_);
      estimator.setViewPoint(0.0f, 0.0f, 0.0f);
      pcl::PointCloud<pcl::Normal> normals;
      estimator.compute(normals);
      // Choose the direction pointing away from the finite-point centroid.
      for (size_t i = 0; i < points->size(); ++i) {
        const auto & point = (*points)[i];
        auto & normal = normals[i];
        if (!pcl::isFinite(point) || !std::isfinite(normal.normal_x) ||
          !std::isfinite(normal.normal_y) || !std::isfinite(normal.normal_z))
        {
          continue;
        }
        const double outward = (point.x - center_x) * normal.normal_x +
          (point.y - center_y) * normal.normal_y + (point.z - center_z) * normal.normal_z;
        if (outward < 0.0) {
          normal.normal_x = -normal.normal_x;
          normal.normal_y = -normal.normal_y;
          normal.normal_z = -normal.normal_z;
        }
      }

      pcl::PCLPointCloud2 original;
      pcl::PCLPointCloud2 normal_fields;
      pcl::PCLPointCloud2 combined;
      pcl_conversions::toPCL(request.cloud, original);
      pcl::toPCLPointCloud2(normals, normal_fields);
      if (!pcl::concatenateFields(original, normal_fields, combined)) {
        response.message = "Could not append normal fields to input cloud";
        return;
      }
      pcl_conversions::fromPCL(combined, response.cloud);
      response.cloud.header = request.cloud.header;
      response.cloud.is_dense = false;
      response.success = true;
      response.message = "Normals estimated";
    } catch (const std::exception & ex) {
      response.message = std::string("Could not estimate normals: ") + ex.what();
    }
  }

  int k_neighbors_;
  rclcpp::Service<Service>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<EstimateNormalsNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("estimate_normals"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

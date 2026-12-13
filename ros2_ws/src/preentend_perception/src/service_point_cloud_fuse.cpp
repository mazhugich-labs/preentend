#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include "preentend_perception/srv/fuse_point_clouds.hpp"

namespace preentend_perception
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Service = srv::FusePointClouds;

struct Layout
{
  std::array<uint32_t, 3> xyz{};
  uint32_t color = 0;
  std::string color_name;
};

Layout validate(const Cloud & cloud)
{
  if (cloud.header.frame_id.empty()) {throw std::invalid_argument("frame_id is empty");}
  if (uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
    uint64_t(cloud.row_step) * cloud.height != cloud.data.size())
  {
    throw std::invalid_argument("Invalid cloud strides or data length");
  }
  Layout layout;
  const std::array<std::string, 3> axes{"x", "y", "z"};
  for (size_t i = 0; i < axes.size(); ++i) {
    size_t matches = 0;
    for (const auto & field : cloud.fields) {
      if (field.name != axes[i]) {continue;}
      ++matches;
      if (field.datatype != Field::FLOAT32 || field.count != 1 ||
        uint64_t(field.offset) + 4 > cloud.point_step)
      {
        throw std::invalid_argument("XYZ fields must be valid scalar FLOAT32");
      }
      layout.xyz[i] = field.offset;
    }
    if (matches != 1) {throw std::invalid_argument("Expected one field named " + axes[i]);}
  }
  for (const auto & field : cloud.fields) {
    if (field.name != "rgb" && field.name != "rgba") {continue;}
    if (!layout.color_name.empty() || field.count != 1 ||
      (field.datatype != Field::FLOAT32 && field.datatype != Field::UINT32 &&
      field.datatype != Field::INT32) || uint64_t(field.offset) + 4 > cloud.point_step)
    {
      throw std::invalid_argument("Expected one valid packed 32-bit rgb or rgba field");
    }
    layout.color = field.offset;
    layout.color_name = field.name;
  }
  return layout;
}

uint32_t read_bits(const uint8_t * data, bool big)
{
  uint32_t bits = 0;
  for (unsigned i = 0; i < 4; ++i) {
    bits |= uint32_t(data[i]) << (8 * (big ? 3 - i : i));
  }
  return bits;
}

float read_xyz(const uint8_t * data, bool big)
{
  const auto bits = read_bits(data, big);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

class FusionService : public rclcpp::Node
{
public:
  FusionService() : Node("service_point_cloud_fuse")
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const int concurrency = declare_parameter<int>("max_concurrent_requests", 4, descriptor);
    const double cache = declare_parameter<double>("tf_cache_seconds", 60.0, descriptor);
    timeout_ = declare_parameter<double>("tf_timeout_seconds", 1.0, descriptor);
    if (concurrency < 1 || concurrency > 64 || !std::isfinite(cache) || cache <= 0 ||
      !std::isfinite(timeout_) || timeout_ < 0 || timeout_ > 60)
    {
      throw std::invalid_argument("Invalid concurrency, TF cache or TF timeout parameters");
    }
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock(), tf2::durationFromSec(cache));
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service_ = create_service<Service>("service_point_cloud_fuse",
      [this](const Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
        try {
          response->fused_cloud = fuse(*request);
          response->success = true;
          response->message = "OK";
        } catch (const std::exception & e) {
          response->message = e.what();
        }
      }, rclcpp::ServicesQoS(), group_);
    RCLCPP_INFO(get_logger(), "Cloud fusion ready with up to %d concurrent requests", concurrency);
  }

private:
  Cloud fuse(const Service::Request & request)
  {
    if (request.clouds.empty()) {throw std::invalid_argument("clouds must not be empty");}
    const float leaf = static_cast<float>(request.voxel_size);
    if (!std::isfinite(leaf) || leaf <= 0 || !std::isfinite(1.0f / leaf)) {
      throw std::invalid_argument("voxel_size must be finite, positive and representable as FLOAT32");
    }
    std::vector<Layout> layouts;
    const auto & clouds = request.clouds;
    for (size_t i = 0; i < clouds.size(); ++i) {
      try {
        layouts.push_back(validate(clouds[i]));
        if (layouts.back().color_name != layouts.front().color_name) {
          throw std::invalid_argument("All clouds must agree on XYZ / XYZRGB / XYZRGBA");
        }
      } catch (const std::exception & e) {
        throw std::invalid_argument("cloud[" + std::to_string(i) + "]: " + e.what());
      }
    }
    if (layouts.front().color_name == "rgba") {
      return fuse_typed<pcl::PointXYZRGBA>(request, layouts, leaf);
    }
    if (layouts.front().color_name == "rgb") {
      return fuse_typed<pcl::PointXYZRGB>(request, layouts, leaf);
    }
    return fuse_typed<pcl::PointXYZ>(request, layouts, leaf);
  }

  template<typename Point>
  Cloud fuse_typed(const Service::Request & request, const std::vector<Layout> & layouts, float leaf)
  {
    auto merged = std::make_shared<pcl::PointCloud<Point>>();
    auto header = request.clouds.front().header;
    header.frame_id = request.target_frame.empty() ? header.frame_id : request.target_frame;
    for (size_t i = 0; i < request.clouds.size(); ++i) {
      const auto & cloud = request.clouds[i];
      const auto & layout = layouts[i];
      if (rclcpp::Time(cloud.header.stamp) > rclcpp::Time(header.stamp)) {
        header.stamp = cloud.header.stamp;
      }
      // An empty input contributes no points and needs no transform.
      if (cloud.width == 0 || cloud.height == 0) {continue;}
      tf2::Transform transform;
      transform.setIdentity();
      if (cloud.header.frame_id != header.frame_id) {
        try {
          const auto tf = buffer_->lookupTransform(header.frame_id, cloud.header.frame_id,
            rclcpp::Time(cloud.header.stamp, get_clock()->get_clock_type()),
            rclcpp::Duration::from_seconds(timeout_));
          const auto & q = tf.transform.rotation;
          const auto & t = tf.transform.translation;
          transform = tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w),
              tf2::Vector3(t.x, t.y, t.z));
        } catch (const std::exception & e) {
          throw std::runtime_error("cloud[" + std::to_string(i) + "] TF: " + e.what());
        }
      }
      for (uint32_t row = 0; row < cloud.height; ++row) {
        for (uint32_t col = 0; col < cloud.width; ++col) {
          const auto * data = cloud.data.data() + size_t(row) * cloud.row_step +
            size_t(col) * cloud.point_step;
          const float x = read_xyz(data + layout.xyz[0], cloud.is_bigendian);
          const float y = read_xyz(data + layout.xyz[1], cloud.is_bigendian);
          const float z = read_xyz(data + layout.xyz[2], cloud.is_bigendian);
          if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {continue;}
          const auto position = transform * tf2::Vector3(x, y, z);
          Point point{};
          point.x = position.x(); point.y = position.y(); point.z = position.z();
          if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            throw std::invalid_argument("Transformed coordinate exceeds FLOAT32 range");
          }
          if constexpr (!std::is_same_v<Point, pcl::PointXYZ>) {
            point.rgba = read_bits(data + layout.color, cloud.is_bigendian);
          }
          if (merged->size() >= static_cast<size_t>(std::numeric_limits<int32_t>::max())) {
            throw std::invalid_argument("Too many input points for PCL voxel filtering");
          }
          merged->push_back(point);
        }
      }
    }
    // PCL otherwise silently skips downsampling when its voxel indices overflow.
    if (!merged->empty()) {
      std::array<double, 3> low{
        std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity()};
      auto high = low;
      for (auto & value : high) {value = -value;}
      const float inverse = 1.0f / leaf;
      for (const auto & point : *merged) {
        const std::array<float, 3> coords{point.x, point.y, point.z};
        for (size_t axis = 0; axis < 3; ++axis) {
          const double index = std::floor(coords[axis] * inverse);
          if (!std::isfinite(index) || index <= std::numeric_limits<int32_t>::min() ||
            index >= std::numeric_limits<int32_t>::max())
          {
            throw std::invalid_argument("Voxel index overflow; increase voxel_size or use a local frame");
          }
          low[axis] = std::min(low[axis], index);
          high[axis] = std::max(high[axis], index);
        }
      }
      const double cells = (high[0] - low[0] + 1) * (high[1] - low[1] + 1) *
        (high[2] - low[2] + 1);
      if (cells > std::numeric_limits<int32_t>::max()) {
        throw std::invalid_argument("Voxel grid exceeds PCL limits; increase voxel_size");
      }
    }
    merged->is_dense = true;
    pcl::VoxelGrid<Point> grid;
    grid.setInputCloud(merged);
    grid.setLeafSize(leaf, leaf, leaf);
    grid.setDownsampleAllData(true);
    pcl::PointCloud<Point> filtered;
    grid.filter(filtered);
    Cloud output;
    pcl::toROSMsg(filtered, output);
    output.header = header;
    output.height = 1;
    return output;
  }

  double timeout_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<Service>::SharedPtr service_;
};
}  // namespace preentend_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<preentend_perception::FusionService>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
      static_cast<size_t>(node->get_parameter("max_concurrent_requests").as_int()));
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("service_point_cloud_fuse"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

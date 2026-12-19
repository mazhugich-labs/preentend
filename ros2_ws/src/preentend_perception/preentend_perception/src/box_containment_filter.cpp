#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

namespace preentend_perception
{
class BoxContainmentFilter : public rclcpp::Node
{
public:
  BoxContainmentFilter()
  : Node("box_containment_filter"), tf_buffer_(get_clock())
  {
    const auto size = declare_parameter<std::vector<double>>("box.size", {6.0, 3.0, 2.5});
    const auto origin = declare_parameter<std::vector<double>>("box.origin", {0.0, 0.0, 1.3});
    const auto rpy = declare_parameter<std::vector<double>>("box.rpy", {0.0, 0.0, 0.0});
    box_frame_ = declare_parameter<std::string>("box.frame", "base_link");
    transform_timeout_ = declare_parameter<double>("transform_timeout", 0.1);
    const auto queue_size = declare_parameter<int>("max_queue_size", 1);
    const bool publish_edges = declare_parameter<bool>("publish_box_edges", true);

    validate_vector("box.size", size);
    validate_vector("box.origin", origin);
    validate_vector("box.rpy", rpy);
    if (std::any_of(size.begin(), size.end(), [](double value) {return value <= 0.0;})) {
      throw std::invalid_argument("box.size dimensions must be positive");
    }
    if (box_frame_.empty()) {
      throw std::invalid_argument("box.frame must not be empty");
    }
    if (!std::isfinite(transform_timeout_) || transform_timeout_ < 0.0 || queue_size < 1) {
      throw std::invalid_argument("transform_timeout must be nonnegative and max_queue_size positive");
    }

    half_size_ = Eigen::Vector3d(size[0] / 2.0, size[1] / 2.0, size[2] / 2.0);
    Eigen::Isometry3d frame_from_box = Eigen::Isometry3d::Identity();
    frame_from_box.translation() = Eigen::Vector3d(origin[0], origin[1], origin[2]);
    frame_from_box.linear() = (
      Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
    box_from_frame_ = frame_from_box.inverse();

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "cloud_out", rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "cloud_in", rclcpp::SensorDataQoS().keep_last(queue_size),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {filter(cloud);});
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);
    if (publish_edges) {
      marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
        "box_edges", rclcpp::QoS(1).reliable().transient_local());
      publish_box_edges(frame_from_box);
    }
  }

private:
  void publish_box_edges(const Eigen::Isometry3d &frame_from_box)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = box_frame_;
    // A zero stamp and frame locking keep the box attached to the latest TF.
    marker.frame_locked = true;
    marker.ns = get_name();
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = frame_from_box.translation().x();
    marker.pose.position.y = frame_from_box.translation().y();
    marker.pose.position.z = frame_from_box.translation().z();
    const Eigen::Quaterniond rotation(frame_from_box.linear());
    marker.pose.orientation.x = rotation.x();
    marker.pose.orientation.y = rotation.y();
    marker.pose.orientation.z = rotation.z();
    marker.pose.orientation.w = rotation.w();
    marker.scale.x = 0.02;  // Line width in metres.
    marker.color.r = 0.2f;
    marker.color.g = 1.0f;
    marker.color.b = 0.2f;
    marker.color.a = 1.0f;
    marker.points.reserve(24);

    std::array<geometry_msgs::msg::Point, 8> corners;
    for (size_t corner = 0; corner < corners.size(); ++corner) {
      corners[corner].x = (corner & 1) ? half_size_.x() : -half_size_.x();
      corners[corner].y = (corner & 2) ? half_size_.y() : -half_size_.y();
      corners[corner].z = (corner & 4) ? half_size_.z() : -half_size_.z();
    }
    for (size_t corner = 0; corner < corners.size(); ++corner) {
      for (size_t axis = 0; axis < 3; ++axis) {
        const size_t other = corner ^ (size_t{1} << axis);
        if (corner < other) {
          marker.points.push_back(corners[corner]);
          marker.points.push_back(corners[other]);
        }
      }
    }
    // Infinite lifetime; transient-local durability serves later RViz subscribers.
    marker_publisher_->publish(marker);
  }

  static void validate_vector(const std::string &name, const std::vector<double> &values)
  {
    if (values.size() != 3 || !std::all_of(values.begin(), values.end(),
      [](double value) {return std::isfinite(value);}))
    {
      throw std::invalid_argument(name + " must contain three finite numbers");
    }
  }

  void filter(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud)
  {
    std::array<uint32_t, 3> offsets;
    const std::array<std::string, 3> names = {"x", "y", "z"};
    for (size_t axis = 0; axis < names.size(); ++axis) {
      const auto field = std::find_if(cloud->fields.begin(), cloud->fields.end(),
        [&](const auto &candidate) {return candidate.name == names[axis];});
      if (field == cloud->fields.end() ||
        field->datatype != sensor_msgs::msg::PointField::FLOAT32 || field->count != 1 ||
        cloud->point_step < sizeof(float) || field->offset > cloud->point_step - sizeof(float))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Dropping cloud: float32 XYZ fields are required");
        return;
      }
      offsets[axis] = field->offset;
    }

    const size_t packed_row_size = static_cast<size_t>(cloud->width) * cloud->point_step;
    const size_t num_points = static_cast<size_t>(cloud->width) * cloud->height;
    if (cloud->row_step < packed_row_size ||
      cloud->data.size() < static_cast<size_t>(cloud->height) * cloud->row_step ||
      num_points * cloud->point_step > std::numeric_limits<uint32_t>::max())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Dropping cloud: invalid point layout or compact row exceeds uint32 size");
      return;
    }
    if (num_points == 0) {
      publisher_->publish(*cloud);
      return;
    }

    Eigen::Isometry3d frame_from_cloud = Eigen::Isometry3d::Identity();
    if (cloud->header.frame_id != box_frame_) {
      try {
        frame_from_cloud = tf2::transformToEigen(tf_buffer_.lookupTransform(
          box_frame_, cloud->header.frame_id, rclcpp::Time(cloud->header.stamp),
          rclcpp::Duration::from_seconds(transform_timeout_)));
      } catch (const tf2::TransformException &error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Dropping cloud: cannot transform '%s' to box frame '%s': %s",
          cloud->header.frame_id.c_str(), box_frame_.c_str(), error.what());
        return;
      }
    }

    const Eigen::Isometry3d box_from_cloud = box_from_frame_ * frame_from_cloud;
    sensor_msgs::msg::PointCloud2 output;
    output.header = cloud->header;
    output.fields = cloud->fields;
    output.is_bigendian = cloud->is_bigendian;
    output.point_step = cloud->point_step;
    output.height = 1;
    output.is_dense = true;
    output.data.resize(num_points * cloud->point_step);
    const uint16_t endian_test = 1;
    const bool host_bigendian = *reinterpret_cast<const uint8_t *>(&endian_test) == 0;
    const bool swap_bytes = cloud->is_bigendian != host_bigendian;

    for (size_t row = 0; row < cloud->height; ++row) {
      for (size_t column = 0; column < cloud->width; ++column) {
        const auto *point = cloud->data.data() + row * cloud->row_step + column * cloud->point_step;
        Eigen::Vector3d coordinates;
        for (size_t axis = 0; axis < offsets.size(); ++axis) {
          uint32_t bits;
          std::memcpy(&bits, point + offsets[axis], sizeof(bits));
          if (swap_bytes) {
            bits = ((bits & 0x000000ffU) << 24) | ((bits & 0x0000ff00U) << 8) |
              ((bits & 0x00ff0000U) >> 8) | ((bits & 0xff000000U) >> 24);
          }
          float value;
          std::memcpy(&value, &bits, sizeof(value));
          coordinates[axis] = value;
        }
        if (!coordinates.allFinite()) {
          continue;
        }
        const Eigen::Vector3d in_box = box_from_cloud * coordinates;
        if ((in_box.array().abs() <= half_size_.array()).all()) {
          std::memcpy(output.data.data() + output.width * output.point_step, point, output.point_step);
          ++output.width;
        }
      }
    }
    output.row_step = output.width * output.point_step;
    output.data.resize(output.row_step);
    publisher_->publish(output);
  }

  std::string box_frame_;
  double transform_timeout_;
  Eigen::Vector3d half_size_;
  Eigen::Isometry3d box_from_frame_;
  tf2_ros::Buffer tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<preentend_perception::BoxContainmentFilter>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("box_containment_filter"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

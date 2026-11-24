#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>

#include <pcl/common/point_tests.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/surface/mls.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

class SurfaceReconstruction : public rclcpp::Node
{
public:
  SurfaceReconstruction() : Node("surface_reconstruction")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/scan/points");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/scan/surface");
    output_directory_ = declare_parameter<std::string>("output_directory", "src/pcd");
    radius_ = declare_parameter<double>("search_radius", 0.05);
    order_ = declare_parameter<int>("polynomial_order", 2);
    min_points_ = declare_parameter<int>("min_input_points", 10);
    if (input_topic.empty() || output_topic.empty() || output_directory_.empty() ||
      !std::isfinite(radius_) || radius_ <= 0.0 || order_ < 1 || order_ > 5 || min_points_ < 3)
    {
      throw std::invalid_argument("Invalid surface reconstruction parameters");
    }
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        latest_cloud_ = std::move(message);
      }, options);
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, qos);
    service_ = create_service<std_srvs::srv::Trigger>(
      "surface_reconstruction",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) { reconstruct(*response); },
      rclcpp::ServicesQoS(), callback_group_);
    RCLCPP_INFO(get_logger(), "Listening to %s; saving PCD files in %s",
      input_topic.c_str(), output_directory_.c_str());
  }

private:
  void reconstruct(std_srvs::srv::Trigger::Response & response)
  {
    std::unique_lock<std::mutex> busy_lock(process_mutex_, std::try_to_lock);
    if (!busy_lock.owns_lock()) {
      response.message = "Surface reconstruction is already running";
      return;
    }
    sensor_msgs::msg::PointCloud2::ConstSharedPtr source;
    {
      std::lock_guard<std::mutex> lock(cloud_mutex_);
      source = latest_cloud_;
    }
    if (!source) {
      response.message = "No fused point cloud has been received on the input topic";
      return;
    }
    try {
      for (const auto & name : {"x", "y", "z"}) {
        const auto field = std::find_if(source->fields.begin(), source->fields.end(),
          [name](const auto & value) {return value.name == name;});
        if (field == source->fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          field->count != 1)
        {
          throw std::runtime_error(std::string("Input cloud requires FLOAT32 field: ") + name);
        }
      }
      pcl::PointCloud<pcl::PointXYZ> input;
      pcl::fromROSMsg(*source, input);
      auto finite = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      finite->reserve(input.size());
      for (const auto & point : input) {
        if (pcl::isFinite(point)) {
          finite->push_back(point);
        }
      }
      if (finite->size() < static_cast<std::size_t>(min_points_)) {
        throw std::runtime_error("Not enough finite points for surface reconstruction");
      }
      pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;
      mls.setInputCloud(finite);
      mls.setSearchMethod(std::make_shared<pcl::search::KdTree<pcl::PointXYZ>>());
      mls.setSearchRadius(radius_);
      mls.setPolynomialOrder(order_);
      mls.setComputeNormals(true);
      pcl::PointCloud<pcl::PointNormal> reconstructed;
      mls.process(reconstructed);
      pcl::PointCloud<pcl::PointNormal> result;
      result.reserve(reconstructed.size());
      for (const auto & point : reconstructed) {
        if (pcl::isFinite(point) && std::isfinite(point.normal_x) &&
          std::isfinite(point.normal_y) && std::isfinite(point.normal_z) &&
          std::isfinite(point.curvature))
        {
          const double norm = std::sqrt(point.normal_x * point.normal_x +
            point.normal_y * point.normal_y + point.normal_z * point.normal_z);
          if (norm > 1e-6) {
            result.push_back(point);
          }
        }
      }
      if (result.empty()) {
        throw std::runtime_error("MLS produced no points with valid normals; check point density and search_radius");
      }
      std::filesystem::create_directories(output_directory_);
      const auto timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      const auto filename = std::filesystem::path(output_directory_) /
        ("surface_" + std::to_string(timestamp) + ".pcd");
      const auto temp_filename = filename.string() + ".tmp";
      try {
        if (pcl::io::savePCDFileBinary(temp_filename, result) != 0) {
          throw std::runtime_error("Failed to write PCD file " + temp_filename);
        }
        std::filesystem::rename(temp_filename, filename);
      } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(temp_filename, ignored);
        throw;
      }
      sensor_msgs::msg::PointCloud2 output;
      pcl::toROSMsg(result, output);
      output.header = source->header;
      publisher_->publish(output);
      response.success = true;
      response.message = "Saved " + std::to_string(result.size()) + " points to " + filename.string();
      RCLCPP_INFO(get_logger(), "%s", response.message.c_str());
    } catch (const std::exception & error) {
      response.message = error.what();
      RCLCPP_ERROR(get_logger(), "Surface reconstruction failed: %s", error.what());
    }
  }

  std::string output_directory_;
  double radius_;
  int order_;
  int min_points_;
  std::mutex cloud_mutex_;
  std::mutex process_mutex_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr latest_cloud_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SurfaceReconstruction>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

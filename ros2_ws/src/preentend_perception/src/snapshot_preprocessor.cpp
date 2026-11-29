#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include "preentend_perception/srv/snapshot_preprocessor.hpp"

class SnapshotPreprocessorNode : public rclcpp::Node
{
public:
  using SnapshotPreprocessor = preentend_perception::srv::SnapshotPreprocessor;

  SnapshotPreprocessorNode()
  : Node("snapshot_preprocessor"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    topics_ = declare_parameter<std::vector<std::string>>(
      "input_topics", std::vector<std::string>{});
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    if (topics_.empty() || target_frame_.empty()) {
      throw std::invalid_argument("input_topics and target_frame must not be empty");
    }
    for (const auto & topic : topics_) {
      if (topic.empty()) {
        throw std::invalid_argument("input topic names must not be empty");
      }
    }

    latest_.resize(topics_.size());
    for (size_t i = 0; i < topics_.size(); ++i) {
      subscriptions_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
          topics_[i], rclcpp::SensorDataQoS(),
          [this, i](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {latest_[i] = cloud;}));
    }
    service_ = create_service<SnapshotPreprocessor>(
      "snapshot_preprocessor",
      [this](const std::shared_ptr<SnapshotPreprocessor::Request>,
        std::shared_ptr<SnapshotPreprocessor::Response> response) {process(*response);});
  }

private:
  void process(SnapshotPreprocessor::Response & response)
  {
    for (size_t i = 0; i < latest_.size(); ++i) {
      if (!latest_[i]) {
        response.message = "No cloud received on " + topics_[i];
        return;
      }
    }
    std::vector<sensor_msgs::msg::PointCloud2> transformed_clouds;
    transformed_clouds.reserve(latest_.size());
    for (size_t i = 0; i < latest_.size(); ++i) {
      try {
        const auto transform = tf_buffer_.lookupTransform(
          target_frame_, latest_[i]->header.frame_id, latest_[i]->header.stamp);
        sensor_msgs::msg::PointCloud2 transformed;
        tf2::doTransform(*latest_[i], transformed, transform);
        transformed.header.stamp = latest_[i]->header.stamp;
        transformed.header.frame_id = target_frame_;
        transformed_clouds.push_back(std::move(transformed));
      } catch (const std::exception & ex) {
        response.message = "Could not transform cloud on " + topics_[i] + ": " + ex.what();
        return;
      }
    }
    response.clouds = std::move(transformed_clouds);
    response.success = true;
    response.message = "Snapshots collected";
  }

  std::vector<std::string> topics_;
  std::string target_frame_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr> latest_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subscriptions_;
  rclcpp::Service<SnapshotPreprocessor>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SnapshotPreprocessorNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("snapshot_preprocessor"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

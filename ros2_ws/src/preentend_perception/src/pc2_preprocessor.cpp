#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/filters/crop_box.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

class Pc2Preprocessor : public rclcpp::Node
{
public:
  Pc2Preprocessor()
      : Node("pc2_preprocessor"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    const auto inputs = declare_parameter<std::vector<std::string>>("input_topics", std::vector<std::string>{});
    const auto outputs = declare_parameter<std::vector<std::string>>("output_topics", std::vector<std::string>{});
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    const auto size = declare_parameter<std::vector<double>>("bbox_size", {5.0, 5.0, 3.0});
    const double frequency = declare_parameter<double>("publish_frequency", 5.0);

    if (inputs.empty() || inputs.size() != outputs.size() || target_frame_.empty() ||
        size.size() != 3 || !std::isfinite(frequency) || frequency <= 0.0)
    {
      throw std::invalid_argument(
          "input_topics and output_topics must be nonempty and equally sized; "
          "target_frame must be nonempty, bbox_size must have three values, and "
          "publish_frequency must be finite and positive");
    }
    for (const auto dimension : size)
    {
      if (!std::isfinite(dimension) || dimension <= 0.0)
      {
        throw std::invalid_argument("bbox_size values must be finite and positive");
      }
    }
    for (size_t i = 0; i < inputs.size(); ++i)
    {
      if (inputs[i].empty() || outputs[i].empty())
      {
        throw std::invalid_argument("topic names must be nonempty");
      }
    }
    min_ = Eigen::Vector4f(-size[0] / 2.0, -size[1] / 2.0, 0.0, 1.0);
    max_ = Eigen::Vector4f(size[0] / 2.0, size[1] / 2.0, size[2], 1.0);
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / frequency));
    if (period.count() <= 0)
    {
      throw std::invalid_argument("publish_frequency is too high");
    }
    latest_.resize(inputs.size());
    for (size_t i = 0; i < inputs.size(); ++i)
    {
      // Each pair has its own group, so processing different clouds can overlap
      // while its subscription and timer cannot access latest_[i] concurrently.
      auto group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      callback_groups_.push_back(group);
      rclcpp::SubscriptionOptions options;
      options.callback_group = group;
      publishers_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>(
          outputs[i], rclcpp::SensorDataQoS()));
      subscriptions_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
          inputs[i], rclcpp::SensorDataQoS(),
          [this, i](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
          { latest_[i] = msg; },
          options));
      timers_.push_back(create_wall_timer(period, [this, i]()
                                          { process_cloud(i); }, group));
    }
  }

  size_t worker_count() const
  {
    return latest_.size() + 1;
  }

private:
  void process_cloud(size_t i)
  {
    if (!latest_[i])
    {
      return;
    }
    sensor_msgs::msg::PointCloud2 transformed;
    try
    {
      const auto transform = tf_buffer_.lookupTransform(
          target_frame_, latest_[i]->header.frame_id, latest_[i]->header.stamp);
      tf2::doTransform(*latest_[i], transformed, transform);
    }
    catch (const tf2::TransformException &ex)
    {
      std::lock_guard<std::mutex> lock(log_mutex_);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Transform unavailable: %s", ex.what());
      return;
    }

    // Crop the full PCL cloud so that fields such as color and intensity are retained.
    pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2);
    pcl_conversions::toPCL(transformed, *cloud);
    pcl::CropBox<pcl::PCLPointCloud2> crop;
    crop.setInputCloud(cloud);
    crop.setMin(min_);
    crop.setMax(max_);
    pcl::PCLPointCloud2 filtered;
    crop.filter(filtered);
    sensor_msgs::msg::PointCloud2 result;
    pcl_conversions::fromPCL(filtered, result);
    result.header = transformed.header;
    publishers_[i]->publish(result);
    latest_[i].reset();
  }

  std::mutex log_mutex_;
  std::string target_frame_;
  Eigen::Vector4f min_;
  Eigen::Vector4f max_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::vector<sensor_msgs::msg::PointCloud2::ConstSharedPtr> latest_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subscriptions_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> publishers_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<Pc2Preprocessor>();
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), node->worker_count());
    executor.add_node(node);
    executor.spin();
  }
  catch (const std::exception &ex)
  {
    RCLCPP_FATAL(rclcpp::get_logger("pc2_preprocessor"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

#include <cmath>
#include <memory>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include "custom_perception/srv/get_fused_point_clouds.hpp"

class PointCloudsFusion : public rclcpp::Node
{
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Service = custom_perception::srv::GetFusedPointClouds;

public:
  PointCloudsFusion()
      : Node("point_clouds_fusion"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    service_ = create_service<Service>(
        "get_fused_point_clouds",
        [this](const std::shared_ptr<Service::Request> request,
               std::shared_ptr<Service::Response> response)
        { handle_request(request, response); });
  }

private:
  void handle_request(
      const std::shared_ptr<Service::Request> &request,
      const std::shared_ptr<Service::Response> &response)
  {
    response->status = false;
    const float leaf = static_cast<float>(request->leaf_size);
    if (request->point_clouds.empty() || request->target_frame.empty() ||
        !std::isfinite(request->leaf_size) || !std::isfinite(leaf) || leaf <= 0.0f)
    {
      RCLCPP_WARN(get_logger(), "A non-empty cloud array and target frame and a positive finite leaf size are required");
      return;
    }

    try
    {
      pcl::PointCloud<pcl::PointXYZ>::Ptr fused(new pcl::PointCloud<pcl::PointXYZ>);
      auto latest_stamp = request->point_clouds.front().header.stamp;
      for (const auto &cloud : request->point_clouds)
      {
        Cloud aligned;
        if (cloud.header.frame_id == request->target_frame)
        {
          aligned = cloud;
        }
        else
        {
          const auto transform = tf_buffer_.lookupTransform(
              request->target_frame, cloud.header.frame_id, rclcpp::Time(cloud.header.stamp));
          tf2::doTransform(cloud, aligned, transform);
        }
        pcl::PointCloud<pcl::PointXYZ> points;
        pcl::fromROSMsg(aligned, points);
        *fused += points;
        if (rclcpp::Time(cloud.header.stamp) > rclcpp::Time(latest_stamp))
        {
          latest_stamp = cloud.header.stamp;
        }
      }

      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setInputCloud(fused);
      voxel.setLeafSize(leaf, leaf, leaf);
      pcl::PointCloud<pcl::PointXYZ> downsampled;
      voxel.filter(downsampled);
      pcl::toROSMsg(downsampled, response->fused_point_clouds);
      response->fused_point_clouds.header.frame_id = request->target_frame;
      response->fused_point_clouds.header.stamp = latest_stamp;
      response->status = true;
    }
    catch (const std::exception &error)
    {
      RCLCPP_WARN(get_logger(), "Point clouds fusion failed: %s", error.what());
    }
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Service<Service>::SharedPtr service_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<PointCloudsFusion>());
  }
  catch (const std::exception &error)
  {
    RCLCPP_FATAL(rclcpp::get_logger("point_clouds_fusion"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

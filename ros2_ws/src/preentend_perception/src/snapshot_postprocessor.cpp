#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "preentend_perception/srv/snapshot_postprocessor.hpp"

class SnapshotPostprocessorNode : public rclcpp::Node
{
public:
  using Service = preentend_perception::srv::SnapshotPostprocessor;

  SnapshotPostprocessorNode() : Node("snapshot_postprocessor")
  {
    const auto voxel_size = declare_parameter<double>("voxel_size", 0.05);
    voxel_size_ = static_cast<float>(voxel_size);
    if (!std::isfinite(voxel_size) || !std::isfinite(voxel_size_) || voxel_size_ <= 0.0f)
    {
      throw std::invalid_argument("voxel_size must be finite and positive");
    }
    service_ = create_service<Service>(
        "snapshot_postprocessor",
        [this](const std::shared_ptr<Service::Request> request,
               std::shared_ptr<Service::Response> response)
        { process(*request, *response); });
  }

private:
  static bool valid_cloud(const sensor_msgs::msg::PointCloud2 &cloud)
  {
    if (cloud.point_step == 0 ||
        static_cast<uint64_t>(cloud.width) * cloud.point_step > cloud.row_step ||
        static_cast<uint64_t>(cloud.row_step) * cloud.height != cloud.data.size())
    {
      return false;
    }
    for (const auto &name : {"x", "y", "z"})
    {
      bool found = false;
      for (const auto &field : cloud.fields)
      {
        if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
            field.count == 1 && static_cast<uint64_t>(field.offset) + sizeof(float) <= cloud.point_step)
        {
          found = true;
          break;
        }
      }
      if (!found)
      {
        return false;
      }
    }
    return true;
  }

  void process(const Service::Request &request, Service::Response &response)
  {
    if (request.clouds.empty())
    {
      response.message = "At least one point cloud is required";
      return;
    }
    const auto &frame = request.clouds.front().header.frame_id;
    if (frame.empty())
    {
      response.message = "Point cloud frame must not be empty";
      return;
    }
    for (size_t i = 0; i < request.clouds.size(); ++i)
    {
      if (request.clouds[i].header.frame_id != frame)
      {
        response.message = "All point clouds must have the same frame";
        return;
      }
      if (!valid_cloud(request.clouds[i]))
      {
        response.message = "Invalid point cloud layout at index " + std::to_string(i);
        return;
      }
    }

    try
    {
      pcl::PCLPointCloud2::Ptr fused(new pcl::PCLPointCloud2);
      auto latest_stamp = request.clouds.front().header.stamp;
      for (size_t i = 0; i < request.clouds.size(); ++i)
      {
        pcl::PCLPointCloud2 cloud;
        pcl_conversions::toPCL(request.clouds[i], cloud);
        if (i == 0)
        {
          *fused = std::move(cloud);
        }
        else if (!pcl::PCLPointCloud2::concatenate(*fused, cloud))
        {
          response.message = "Point fields are incompatible at index " + std::to_string(i);
          return;
        }
        if (rclcpp::Time(request.clouds[i].header.stamp) > rclcpp::Time(latest_stamp))
        {
          latest_stamp = request.clouds[i].header.stamp;
        }
      }
      pcl::VoxelGrid<pcl::PCLPointCloud2> filter;
      filter.setInputCloud(fused);
      filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
      pcl::PCLPointCloud2 result;
      filter.filter(result);
      pcl_conversions::fromPCL(result, response.cloud);
      response.cloud.header.frame_id = frame;
      response.cloud.header.stamp = latest_stamp;
      response.success = true;
      response.message = "Point clouds fused and downsampled";
    }
    catch (const std::exception &ex)
    {
      response.message = std::string("Could not process clouds: ") + ex.what();
    }
  }

  float voxel_size_;
  rclcpp::Service<Service>::SharedPtr service_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<SnapshotPostprocessorNode>());
  }
  catch (const std::exception &ex)
  {
    RCLCPP_FATAL(rclcpp::get_logger("snapshot_postprocessor"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <filesystem>
#include <memory>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <utility>

#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "preentend_perception/srv/select_scan_split.hpp"

class ScanSplitPolygonNode : public rclcpp::Node
{
public:
  using SelectScanSplit = preentend_perception::srv::SelectScanSplit;

  ScanSplitPolygonNode() : Node("scan_split_polygon")
  {
    directory_ = declare_parameter<std::string>("scan_directory", "/home/ros2_ws/scans");
    frame_ = declare_parameter<std::string>("frame_id", "base_link");
    const double frequency = declare_parameter<double>("publish_frequency", 1.0);
    padding_ = declare_parameter<double>("padding", 0.05);
    if (!std::filesystem::path(directory_).is_absolute() || frame_.empty() ||
      !std::isfinite(frequency) || frequency <= 0.0 ||
      !std::isfinite(padding_) || padding_ < 0.0)
    {
      throw std::invalid_argument("scan_directory must be absolute, frame_id nonempty, "
              "publish_frequency positive, and padding nonnegative");
    }
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / frequency));
    if (period.count() <= 0) {
      throw std::invalid_argument("publish_frequency is too high");
    }
    publisher_ = create_publisher<geometry_msgs::msg::PolygonStamped>(
      "scan_split_polygon", rclcpp::QoS(1).reliable().transient_local());
    service_ = create_service<SelectScanSplit>(
      "select_scan_split", [this](const std::shared_ptr<SelectScanSplit::Request> request,
        std::shared_ptr<SelectScanSplit::Response> response) {select(*request, *response);});
    stop_service_ = create_service<std_srvs::srv::Trigger>(
      "stop_scan_split", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        if (has_polygon_) {
          has_polygon_ = false;
          // Replace the latched polygon so late subscribers do not see stale geometry.
          geometry_msgs::msg::PolygonStamped empty;
          empty.header.frame_id = frame_;
          empty.header.stamp = now();
          publisher_->publish(empty);
          selected_polygon_ = geometry_msgs::msg::PolygonStamped();
        }
        response->success = true;
        response->message = "Scan split publishing stopped";
      });
    timer_ = create_wall_timer(period, [this]() {publish();});
  }

private:
  static bool valid_id(const std::string & id)
  {
    return !id.empty() && id != "." && id != ".." &&
           id.find('/') == std::string::npos && id.find('\\') == std::string::npos &&
           id.find('\0') == std::string::npos;
  }

  void select(const SelectScanSplit::Request & request, SelectScanSplit::Response & response)
  {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    try {
      std::filesystem::path path;
      if (request.session_id.empty() && request.scan_id.empty()) {
        const std::filesystem::path root(directory_);
        if (!std::filesystem::is_directory(root)) {
          response.message = "Scan directory does not exist: " + root.string();
          return;
        }
        std::filesystem::file_time_type newest;
        for (const auto & session : std::filesystem::directory_iterator(root)) {
          if (!session.is_directory()) {
            continue;
          }
          for (const auto & scan : std::filesystem::directory_iterator(session.path())) {
            if (!scan.is_regular_file() || scan.path().extension() != ".pcd") {
              continue;
            }
            const auto modified = scan.last_write_time();
            if (path.empty() || modified > newest || (modified == newest && scan.path() > path)) {
              path = scan.path();
              newest = modified;
            }
          }
        }
        if (path.empty()) {
          response.message = "No saved scans found in " + root.string();
          return;
        }
      } else {
        if (!valid_id(request.session_id) || !valid_id(request.scan_id)) {
          response.message = "Provide both IDs as nonempty path components, or leave both empty";
          return;
        }
        path = std::filesystem::path(directory_) / request.session_id / (request.scan_id + ".pcd");
      }
      if (!std::filesystem::is_regular_file(path)) {
        response.message = "Scan file does not exist: " + path.string();
        return;
      }
      pcl::PCLPointCloud2 raw;
      if (pcl::io::loadPCDFile(path.string(), raw) < 0) {
        response.message = "Could not read PCD file: " + path.string();
        return;
      }
      for (const auto & name : {"x", "y", "z"}) {
        const auto field = std::find_if(raw.fields.begin(), raw.fields.end(),
            [name](const pcl::PCLPointField & entry) {
              return entry.name == name && entry.datatype == pcl::PCLPointField::FLOAT32 &&
                     entry.count == 1;
            });
        if (field == raw.fields.end() ||
          static_cast<uint64_t>(field->offset) + sizeof(float) > raw.point_step)
        {
          response.message = "Scan must contain float32 x, y, and z fields";
          return;
        }
      }
      pcl::fromPCLPointCloud2(raw, cloud);
      // Estimate the model's horizontal major axis and point-cloud centroid.
      double sum_x = 0.0;
      double sum_y = 0.0;
      size_t count = 0;
      double min_z = std::numeric_limits<double>::infinity();
      double max_z = -min_z;
      for (const auto & point : cloud) {
        if (!pcl::isFinite(point)) {
          continue;
        }
        sum_x += point.x;
        sum_y += point.y;
        min_z = std::min(min_z, static_cast<double>(point.z));
        max_z = std::max(max_z, static_cast<double>(point.z));
        ++count;
      }
      if (count < 3) {
        response.message = "Scan must contain at least three finite XYZ points";
        return;
      }
      const double center_x = sum_x / count;
      const double center_y = sum_y / count;
      double xx = 0.0;
      double xy = 0.0;
      double yy = 0.0;
      for (const auto & point : cloud) {
        if (!pcl::isFinite(point)) {
          continue;
        }
        const double dx = point.x - center_x;
        const double dy = point.y - center_y;
        xx += dx * dx;
        xy += dx * dy;
        yy += dy * dy;
      }
      const double variance = xx + yy;
      const double axis_difference = std::hypot(xx - yy, 2.0 * xy);
      if (variance <= 1e-12 || axis_difference <= variance * 1e-6) {
        response.message = "Cannot determine a unique horizontal long axis for this scan";
        return;
      }
      const double angle = 0.5 * std::atan2(2.0 * xy, xx - yy);
      const double axis_x = std::cos(angle);
      const double axis_y = std::sin(angle);
      double min_along = std::numeric_limits<double>::infinity();
      double max_along = -min_along;
      for (const auto & point : cloud) {
        if (!pcl::isFinite(point)) {
          continue;
        }
        const double along = (point.x - center_x) * axis_x + (point.y - center_y) * axis_y;
        min_along = std::min(min_along, along);
        max_along = std::max(max_along, along);
      }
      min_along -= padding_;
      max_along += padding_;
      min_z -= padding_;
      max_z += padding_;
      if (!std::isfinite(min_along) || !std::isfinite(max_along) ||
        !std::isfinite(min_z) || !std::isfinite(max_z) ||
        min_along >= max_along || min_z >= max_z)
      {
        response.message = "Scan bounds and padding do not form a finite polygon";
        return;
      }
      geometry_msgs::msg::PolygonStamped polygon;
      polygon.header.frame_id = frame_;
      for (const auto & az : {std::pair<double, double>{min_along, min_z},
          {max_along, min_z}, {max_along, max_z}, {min_along, max_z}})
      {
        geometry_msgs::msg::Point32 point;
        point.x = static_cast<float>(center_x + az.first * axis_x);
        point.y = static_cast<float>(center_y + az.first * axis_y);
        point.z = static_cast<float>(az.second);
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
          response.message = "Scan bounds exceed the polygon coordinate range";
          return;
        }
        polygon.polygon.points.push_back(point);
      }
      polygon.header.stamp = now();
      selected_polygon_ = polygon;
      has_polygon_ = true;
      response.polygon = polygon;
      response.success = true;
      response.message = "Scan split polygon selected: " + path.string();
      publisher_->publish(selected_polygon_);
    } catch (const std::exception & ex) {
      response.message = std::string("Could not load scan: ") + ex.what();
    }
  }

  void publish()
  {
    if (has_polygon_) {
      selected_polygon_.header.stamp = now();
      publisher_->publish(selected_polygon_);
    }
  }

  std::string directory_;
  std::string frame_;
  double padding_;
  bool has_polygon_ = false;
  geometry_msgs::msg::PolygonStamped selected_polygon_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr publisher_;
  rclcpp::Service<SelectScanSplit>::SharedPtr service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<ScanSplitPolygonNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("scan_split_polygon"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

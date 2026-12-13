#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/srv/b_box_approx.hpp"

namespace preentend_perception
{
class BBoxService : public rclcpp::Node
{
  using Approx = srv::BBoxApprox;
public:
  BBoxService() : Node("service_bbox_approx")
  {
    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    approx_ = create_service<Approx>("service_bbox_approx",
      [](Approx::Request::SharedPtr req, Approx::Response::SharedPtr res) {
        try {
          const auto & cloud = req->cloud;
          if (cloud.header.frame_id.empty() || !std::isfinite(req->padding) || req->padding < 0 ||
            !std::isfinite(req->minimum_size) || req->minimum_size <= 0 ||
            uint64_t(cloud.row_step) * cloud.height != cloud.data.size() ||
            uint64_t(cloud.width) * cloud.point_step > cloud.row_step)
          {throw std::invalid_argument("Invalid cloud layout, frame, padding or minimum_size");}
          std::array<uint32_t, 3> offsets{};
          const std::array<std::string, 3> names{"x", "y", "z"};
          for (size_t axis = 0; axis < 3; ++axis) {
            size_t found = 0;
            for (const auto & field : cloud.fields) {
              if (field.name != names[axis]) {continue;}
              ++found;
              if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 || field.count != 1 ||
                uint64_t(field.offset) + 4 > cloud.point_step)
              {throw std::invalid_argument("XYZ fields must be scalar FLOAT32");}
              offsets[axis] = field.offset;
            }
            if (found != 1) {throw std::invalid_argument("Missing or duplicate XYZ field");}
          }
          std::array<double, 3> low{
            INFINITY, INFINITY, INFINITY}, high{-INFINITY, -INFINITY, -INFINITY};
          size_t count = 0;
          for (uint32_t row = 0; row < cloud.height; ++row) {
            for (uint32_t col = 0; col < cloud.width; ++col) {
              const auto * point = cloud.data.data() + size_t(row) * cloud.row_step +
                size_t(col) * cloud.point_step;
              std::array<float, 3> xyz{};
              for (size_t axis = 0; axis < 3; ++axis) {
                uint32_t bits = 0;
                for (unsigned byte = 0; byte < 4; ++byte) {
                  bits |= uint32_t(point[offsets[axis] + byte]) <<
                    (8 * (cloud.is_bigendian ? 3 - byte : byte));
                }
                std::memcpy(&xyz[axis], &bits, sizeof(float));
              }
              if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
                continue;
              }
              ++count;
              for (size_t axis = 0; axis < 3; ++axis) {
                low[axis] = std::min(low[axis], double(xyz[axis]));
                high[axis] = std::max(high[axis], double(xyz[axis]));
              }
            }
          }
          if (!count) {throw std::invalid_argument("Cloud contains no finite points");}
          res->header = cloud.header;
          res->pose.orientation.w = 1.0;
          res->pose.position.x = (low[0] + high[0]) / 2;
          res->pose.position.y = (low[1] + high[1]) / 2;
          res->pose.position.z = (low[2] + high[2]) / 2;
          res->size.x = std::max(req->minimum_size, high[0] - low[0] + 2 * req->padding);
          res->size.y = std::max(req->minimum_size, high[1] - low[1] + 2 * req->padding);
          res->size.z = std::max(req->minimum_size, high[2] - low[2] + 2 * req->padding);
          if (!std::isfinite(res->size.x) || !std::isfinite(res->size.y) ||
            !std::isfinite(res->size.z)) {throw std::invalid_argument("Bounding box overflow");}
          res->success = true;
          res->message = "OK";
        } catch (const std::exception & e) {res->message = e.what();}
      }, rclcpp::ServicesQoS(), group_);

  }
private:
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Service<Approx>::SharedPtr approx_;
};
}  // namespace preentend_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<preentend_perception::BBoxService>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("service_bbox_approx"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

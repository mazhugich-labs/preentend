#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/srv/average_point_clouds.hpp"

namespace preentend_perception
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
using Service = srv::AveragePointClouds;

// Explicit byte order also supports big-endian PointCloud2 messages.
uint32_t read_u32(const uint8_t * data, bool big)
{
  uint32_t value = 0;
  for (unsigned i = 0; i < 4; ++i) {
    value |= uint32_t(data[i]) << (8 * (big ? 3 - i : i));
  }
  return value;
}

void write_u32(uint8_t * data, uint32_t value, bool big)
{
  for (unsigned i = 0; i < 4; ++i) {
    data[i] = static_cast<uint8_t>(value >> (8 * (big ? 3 - i : i)));
  }
}

float read_float(const uint8_t * data, bool big)
{
  const uint32_t bits = read_u32(data, big);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void write_float(uint8_t * data, float value, bool big)
{
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  write_u32(data, bits, big);
}

Cloud average(const std::vector<Cloud> & clouds)
{
  if (clouds.empty()) {throw std::invalid_argument("clouds must not be empty");}
  const auto & first = clouds.front();
  if (first.width == 0 || first.height <= 1 || first.header.frame_id.empty()) {
    throw std::invalid_argument("Expected nonempty organized clouds with a frame_id");
  }
  std::array<uint32_t, 3> xyz{};
  int color_offset = -1;
  bool rgba = false;
  std::unordered_set<std::string> names;
  for (const auto & field : first.fields) {
    if (!names.insert(field.name).second) {
      throw std::invalid_argument("Duplicate point field: " + field.name);
    }
    uint32_t size = 0;
    switch (field.datatype) {
      case Field::INT8: case Field::UINT8: size = 1; break;
      case Field::INT16: case Field::UINT16: size = 2; break;
      case Field::INT32: case Field::UINT32: case Field::FLOAT32: size = 4; break;
      case Field::FLOAT64: size = 8; break;
      default: throw std::invalid_argument("Unsupported point field datatype");
    }
    if (field.count == 0 || uint64_t(field.offset) + uint64_t(field.count) * size >
      first.point_step)
    {
      throw std::invalid_argument("Point field exceeds point_step: " + field.name);
    }
    for (size_t axis = 0; axis < 3; ++axis) {
      if (field.name == std::array<std::string, 3>{"x", "y", "z"}[axis]) {
        if (field.datatype != Field::FLOAT32 || field.count != 1) {
          throw std::invalid_argument("XYZ fields must be scalar FLOAT32");
        }
        xyz[axis] = field.offset;
      }
    }
    if (field.name == "rgb" || field.name == "rgba") {
      if (color_offset >= 0 || field.count != 1 ||
        (field.datatype != Field::FLOAT32 && field.datatype != Field::UINT32 &&
        field.datatype != Field::INT32))
      {
        throw std::invalid_argument("Expected one scalar packed 32-bit rgb or rgba field");
      }
      if (field.offset > static_cast<uint32_t>(std::numeric_limits<int>::max())) {
        throw std::invalid_argument("Color offset exceeds supported range");
      }
      color_offset = static_cast<int>(field.offset);
      rgba = field.name == "rgba";
    }
  }
  if (!names.count("x") || !names.count("y") || !names.count("z")) {
    throw std::invalid_argument("Missing x, y or z field");
  }
  // Overlapping fields would make updating XYZ/RGB corrupt other declared fields.
  for (size_t i = 0; i < first.fields.size(); ++i) {
    for (size_t j = i + 1; j < first.fields.size(); ++j) {
      const auto & a = first.fields[i];
      const auto & b = first.fields[j];
      auto field_size = [](uint8_t type) -> uint32_t {
          return type <= Field::UINT8 ? 1 : type <= Field::UINT16 ? 2 :
                 type <= Field::FLOAT32 ? 4 : 8;
        };
      if (uint64_t(a.offset) < uint64_t(b.offset) + uint64_t(b.count) * field_size(b.datatype) &&
        uint64_t(b.offset) < uint64_t(a.offset) + uint64_t(a.count) * field_size(a.datatype))
      {
        throw std::invalid_argument("Overlapping point fields are not supported");
      }
    }
  }
  size_t newest = 0;
  for (size_t i = 0; i < clouds.size(); ++i) {
    const auto & cloud = clouds[i];
    if (cloud.width != first.width || cloud.height != first.height ||
      cloud.header.frame_id != first.header.frame_id || cloud.point_step != first.point_step ||
      cloud.fields != first.fields || cloud.is_bigendian != first.is_bigendian ||
      uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
      uint64_t(cloud.row_step) * cloud.height != cloud.data.size())
    {
      throw std::invalid_argument("cloud[" + std::to_string(i) +
              "]: incompatible frame, dimensions, layout or data length");
    }
    const auto & stamp = cloud.header.stamp;
    const auto & latest = clouds[newest].header.stamp;
    if (stamp.sec > latest.sec || (stamp.sec == latest.sec && stamp.nanosec >= latest.nanosec)) {
      newest = i;
    }
  }
  Cloud output = clouds[newest];
  output.is_dense = true;
  for (uint32_t row = 0; row < first.height; ++row) {
    for (uint32_t col = 0; col < first.width; ++col) {
      std::array<double, 3> sum{};
      std::array<double, 4> color{};
      size_t count = 0;
      for (const auto & cloud : clouds) {
        const auto * point = cloud.data.data() + size_t(row) * cloud.row_step +
          size_t(col) * cloud.point_step;
        const std::array<float, 3> value{
          read_float(point + xyz[0], cloud.is_bigendian),
          read_float(point + xyz[1], cloud.is_bigendian),
          read_float(point + xyz[2], cloud.is_bigendian)};
        if (!std::isfinite(value[0]) || !std::isfinite(value[1]) || !std::isfinite(value[2])) {
          continue;
        }
        ++count;
        for (size_t axis = 0; axis < 3; ++axis) {sum[axis] += value[axis];}
        if (color_offset >= 0) {
          const uint32_t packed = read_u32(point + color_offset, cloud.is_bigendian);
          for (size_t channel = 0; channel < (rgba ? 4u : 3u); ++channel) {
            color[channel] += (packed >> (8 * channel)) & 0xff;
          }
        }
      }
      auto * point = output.data.data() + size_t(row) * output.row_step +
        size_t(col) * output.point_step;
      for (size_t axis = 0; axis < 3; ++axis) {
        write_float(point + xyz[axis], count ? static_cast<float>(sum[axis] / count) :
          std::numeric_limits<float>::quiet_NaN(), output.is_bigendian);
      }
      if (count == 0) {output.is_dense = false;}
      if (count && color_offset >= 0) {
        uint32_t packed = rgba ? 0u : read_u32(point + color_offset, output.is_bigendian) &
          0xff000000u;
        for (size_t channel = 0; channel < (rgba ? 4u : 3u); ++channel) {
          packed |= static_cast<uint32_t>(std::lround(color[channel] / count)) << (8 * channel);
        }
        write_u32(point + color_offset, packed, output.is_bigendian);
      }
    }
  }
  return output;
}

class AverageService : public rclcpp::Node
{
public:
  AverageService() : Node("service_point_cloud_avg")
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const int concurrency = declare_parameter<int>("max_concurrent_requests", 4, descriptor);
    if (concurrency < 1 || concurrency > 64) {
      throw std::invalid_argument("max_concurrent_requests must be between 1 and 64");
    }
    callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service_ = create_service<Service>("service_point_cloud_avg",
      [this](const Service::Request::SharedPtr request, Service::Response::SharedPtr response) {
        RCLCPP_DEBUG(get_logger(), "avg_request_begin: %zu clouds", request->clouds.size());
        // All averaging state belongs to this request; callbacks can safely overlap.
        try {
          response->averaged_cloud = average(request->clouds);
          response->success = true;
          response->message = "OK";
        } catch (const std::exception & e) {
          response->success = false;
          response->message = e.what();
        }
        RCLCPP_DEBUG(get_logger(), "avg_request_end: success=%d", response->success);
      }, rclcpp::ServicesQoS(), callback_group_);
    RCLCPP_INFO(get_logger(), "Point cloud averaging ready with up to %d concurrent requests",
      concurrency);
  }

private:
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Service<Service>::SharedPtr service_;
};
}  // namespace preentend_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<preentend_perception::AverageService>();
    rclcpp::executors::MultiThreadedExecutor executor(
      rclcpp::ExecutorOptions(),
      static_cast<size_t>(node->get_parameter("max_concurrent_requests").as_int()));
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("service_point_cloud_avg"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

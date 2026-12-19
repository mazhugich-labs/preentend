#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#include <unistd.h>

#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/srv/fuse_point_clouds.hpp"

namespace preentend_perception
{
namespace fs = std::filesystem;
using Field = pcl::PCLPointField;

template<typename T> double read_value(const uint8_t *data)
{
  T value;
  std::memcpy(&value, data, sizeof(value));
  return static_cast<double>(value);
}

template<typename T> void write_value(uint8_t *data, double value)
{
  const auto typed = static_cast<T>(value);
  std::memcpy(data, &typed, sizeof(typed));
}

struct Component
{
  uint32_t offset;
  uint8_t type;
  size_t size() const
  {
    switch (type) {
      case Field::INT8: case Field::UINT8: return 1;
      case Field::INT16: case Field::UINT16: return 2;
      case Field::INT32: case Field::UINT32: case Field::FLOAT32: return 4;
      case Field::FLOAT64: return 8;
      default: throw std::invalid_argument("Unsupported PCD field datatype");
    }
  }
  double read(const uint8_t *point) const
  {
    const auto *data = point + offset;
    switch (type) {
      case Field::INT8: return read_value<int8_t>(data);
      case Field::UINT8: return read_value<uint8_t>(data);
      case Field::INT16: return read_value<int16_t>(data);
      case Field::UINT16: return read_value<uint16_t>(data);
      case Field::INT32: return read_value<int32_t>(data);
      case Field::UINT32: return read_value<uint32_t>(data);
      case Field::FLOAT32: return read_value<float>(data);
      case Field::FLOAT64: return read_value<double>(data);
      default: throw std::invalid_argument("Unsupported PCD field datatype");
    }
  }
  void write(uint8_t *point, double value) const
  {
    auto *data = point + offset;
    switch (type) {
      case Field::INT8: return write_value<int8_t>(data, value);
      case Field::UINT8: return write_value<uint8_t>(data, value);
      case Field::INT16: return write_value<int16_t>(data, value);
      case Field::UINT16: return write_value<uint16_t>(data, value);
      case Field::INT32: return write_value<int32_t>(data, value);
      case Field::UINT32: return write_value<uint32_t>(data, value);
      case Field::FLOAT32: return write_value<float>(data, value);
      case Field::FLOAT64: return write_value<double>(data, value);
      default: throw std::invalid_argument("Unsupported PCD field datatype");
    }
  }
};

// Sparse voxel keys avoid allocating a dense grid or overflowing a flattened
// 32-bit grid index for fine leaf sizes and large coordinate ranges.
using Key = std::array<int64_t, 3>;
struct KeyHash
{
  size_t operator()(const Key &key) const
  {
    size_t hash = 0;
    for (const auto value : key) {
      hash ^= std::hash<int64_t>{}(value) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
    }
    return hash;
  }
};

class Voxels
{
public:
  explicit Voxels(double leaf_size) : leaf_size_(leaf_size) {}

  void add(const pcl::PCLPointCloud2 &cloud)
  {
    if (cloud.point_step == 0 || cloud.row_step < uint64_t{cloud.width} * cloud.point_step ||
      cloud.data.size() < uint64_t{cloud.height} * cloud.row_step)
    {
      throw std::invalid_argument("Invalid PCD point layout");
    }
    const uint16_t endian_test = 1;
    if (cloud.is_bigendian != (*reinterpret_cast<const uint8_t *>(&endian_test) == 0)) {
      throw std::invalid_argument("PCD endianness does not match this host");
    }
    if (components_.empty()) {
      schema_ = cloud;
      schema_.data.clear();
      initialize_fields(cloud);
    } else if (cloud.point_step != schema_.point_step ||
      !std::equal(cloud.fields.begin(), cloud.fields.end(), schema_.fields.begin(), schema_.fields.end(),
      [](const auto &left, const auto &right) {
        return left.name == right.name && left.offset == right.offset &&
          left.datatype == right.datatype && left.count == right.count;
      }))
    {
      throw std::invalid_argument("Input PCD field schemas do not match");
    }
    input_points += uint64_t{cloud.width} * cloud.height;
    for (size_t row = 0; row < cloud.height; ++row) {
      for (size_t col = 0; col < cloud.width; ++col) {
        const auto *point = cloud.data.data() + row * cloud.row_step + col * cloud.point_step;
        Key key;
        bool finite = true;
        for (size_t axis = 0; axis < 3; ++axis) {
          const double coordinate = xyz_[axis].read(point);
          if (!std::isfinite(coordinate)) {
            finite = false;
            break;
          }
          const long double index = std::floor(static_cast<long double>(coordinate) / leaf_size_);
          if (index <= std::numeric_limits<int64_t>::min() ||
            index >= std::numeric_limits<int64_t>::max())
          {
            throw std::invalid_argument("Voxel index overflows int64; increase leaf_size");
          }
          key[axis] = static_cast<int64_t>(index);
        }
        if (!finite) {
          continue;
        }
        const auto [entry, inserted] = lookup_.emplace(key, sums_.size());
        if (inserted) {
          sums_.push_back(std::vector<double>(components_.size(), 0.0));
          counts_.push_back(0);
        }
        const auto voxel = entry->second;
        ++counts_[voxel];
        for (size_t i = 0; i < components_.size(); ++i) {
          sums_[voxel][i] += components_[i].read(point);
        }
      }
    }
  }

  pcl::PCLPointCloud2 result() const
  {
    if (sums_.empty()) {
      throw std::invalid_argument("No finite XYZ points found in input PCD files");
    }
    if (sums_.size() > std::numeric_limits<uint32_t>::max() / schema_.point_step) {
      throw std::invalid_argument("Fused cloud exceeds the PCD row size limit");
    }
    auto output = schema_;
    output.width = static_cast<uint32_t>(sums_.size());
    output.height = 1;
    output.row_step = output.width * output.point_step;
    output.data.resize(output.row_step, 0);
    output.is_dense = true;
    for (size_t voxel = 0; voxel < sums_.size(); ++voxel) {
      auto *point = output.data.data() + voxel * output.point_step;
      for (size_t i = 0; i < components_.size(); ++i) {
        components_[i].write(point, sums_[voxel][i] / counts_[voxel]);
      }
    }
    return output;
  }

  uint64_t input_points = 0;

private:
  void initialize_fields(const pcl::PCLPointCloud2 &cloud)
  {
    std::set<std::string> names;
    for (const auto &field : cloud.fields) {
      const Component scalar{field.offset, field.datatype};
      const auto bytes = scalar.size();
      if (field.count == 0 || uint64_t{field.offset} + uint64_t{bytes} * field.count > cloud.point_step ||
        !names.insert(field.name).second)
      {
        throw std::invalid_argument("Invalid or duplicate PCD field: " + field.name);
      }
      if (field.name == "_") {
        continue;  // PCL's explicit padding field.
      }
      if (field.name == "rgb" || field.name == "rgba") {
        if (bytes != 4 || field.count != 1) {
          throw std::invalid_argument("Packed RGB/RGBA fields must contain one 32-bit value");
        }
        for (uint32_t channel = 0; channel < 4; ++channel) {
          components_.push_back({field.offset + channel, Field::UINT8});
        }
      } else {
        for (uint32_t i = 0; i < field.count; ++i) {
          components_.push_back({static_cast<uint32_t>(field.offset + i * bytes), field.datatype});
        }
      }
    }
    const std::array<std::string, 3> axes = {"x", "y", "z"};
    for (size_t i = 0; i < axes.size(); ++i) {
      const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [&](const auto &candidate) {return candidate.name == axes[i];});
      if (field == cloud.fields.end() || field->count != 1 ||
        (field->datatype != Field::FLOAT32 && field->datatype != Field::FLOAT64))
      {
        throw std::invalid_argument("PCD files require scalar float32 or float64 XYZ fields");
      }
      xyz_[i] = {field->offset, field->datatype};
    }
  }

  double leaf_size_;
  pcl::PCLPointCloud2 schema_;
  std::array<Component, 3> xyz_;
  std::vector<Component> components_;
  std::unordered_map<Key, size_t, KeyHash> lookup_;
  std::vector<std::vector<double>> sums_;
  std::vector<uint64_t> counts_;
};

static std::string read_frame(const fs::path &path)
{
  std::ifstream input(path, std::ios::binary);
  std::string line, frame;
  while (std::getline(input, line)) {
    if (line.rfind("# frame_id:", 0) == 0) {
      std::istringstream value(line.substr(11));
      value >> frame;
    }
    if (line.rfind("DATA ", 0) == 0) {
      break;
    }
  }
  return frame;
}

class FusePointCloudsService : public rclcpp::Node
{
public:
  FusePointCloudsService() : Node("fuse_point_clouds_service")
  {
    auto folder = declare_parameter<std::string>("jobs_folder", "~/preentend_jobs");
    const auto leaf_size = declare_parameter<double>("leaf_size", 0.01);
    if (folder.empty() || !std::isfinite(leaf_size) || leaf_size <= 0.0) {
      throw std::invalid_argument("jobs_folder must be nonempty; leaf_size must be positive and finite");
    }
    if (folder.rfind("~/", 0) == 0) {
      const auto *home = std::getenv("HOME");
      if (!home) {
        throw std::invalid_argument("Cannot expand jobs_folder: HOME is unset");
      }
      folder = std::string(home) + folder.substr(1);
    }
    jobs_folder_ = fs::weakly_canonical(fs::absolute(folder));
    parameter_callback_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &parameter : parameters) {
          if (parameter.get_name() == "leaf_size" &&
            (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
            !std::isfinite(parameter.as_double()) || parameter.as_double() <= 0.0))
          {
            result.successful = false;
            result.reason = "leaf_size must be a positive finite double in metres";
            break;
          }
        }
        return result;
      });
    server_ = create_service<srv::FusePointClouds>("fuse_point_clouds",
      [this](const std::shared_ptr<srv::FusePointClouds::Request> request,
      std::shared_ptr<srv::FusePointClouds::Response> response) {fuse(*request, *response);});
    RCLCPP_INFO(get_logger(), "Fusing scans in %s with leaf_size %.6g m",
      jobs_folder_.c_str(), leaf_size);
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  void fuse(const srv::FusePointClouds::Request &request, srv::FusePointClouds::Response &response)
  {
    response.status = false;
    response.cloud_id.clear();
    fs::path temporary;
    try {
      // Take one snapshot per request so accepted parameter updates affect the
      // next fusion and the voxel grid/message always use the same value.
      const auto leaf_size = get_parameter("leaf_size").as_double();
      const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
      if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
        throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
      }
      const fs::path relative = fs::path(request.job_id) / request.scan_id;
      const auto directory = jobs_folder_ / relative;
      if (!inside_jobs(directory)) {
        throw std::invalid_argument("Scan path escapes jobs_folder through a symlink");
      }
      if (!fs::is_directory(directory)) {
        throw std::invalid_argument("Scan directory does not exist: " + relative.string());
      }
      std::vector<fs::path> inputs;
      for (const auto &entry : fs::directory_iterator(directory)) {
        const auto filename = entry.path().filename().string();
        if (filename.front() != '.' && filename != "fused.pcd" && entry.path().extension() == ".pcd" &&
          entry.is_regular_file())
        {
          if (!inside_jobs(entry.path())) {
            throw std::invalid_argument("Input PCD escapes jobs_folder: " + filename);
          }
          inputs.push_back(entry.path());
        }
      }
      std::sort(inputs.begin(), inputs.end());
      if (inputs.empty()) {
        throw std::invalid_argument("No input PCD files found in " + relative.string());
      }
      Voxels voxels(leaf_size);
      std::string frame;
      for (size_t i = 0; i < inputs.size(); ++i) {
        try {
          const auto file_frame = read_frame(inputs[i]);
          if (i == 0) {
            frame = file_frame;
          } else if (frame != file_frame) {
            throw std::invalid_argument("Input PCD frame metadata does not match");
          }
          pcl::PCLPointCloud2 cloud;
          if (pcl::io::loadPCDFile(inputs[i].string(), cloud) < 0) {
            throw std::invalid_argument("Cannot read PCD file");
          }
          voxels.add(cloud);
        } catch (const std::exception &error) {
          throw std::runtime_error(inputs[i].filename().string() + ": " + error.what());
        }
      }
      const auto output = voxels.result();
      auto pattern = (directory / ".fused-XXXXXX").string();
      const int descriptor = mkstemp(pattern.data());
      if (descriptor < 0) {
        throw std::runtime_error("Cannot create temporary fused PCD in scan directory");
      }
      temporary = pattern;
      close(descriptor);
      std::ofstream file(temporary, std::ios::binary | std::ios::trunc);
      if (!frame.empty()) {
        file << "# frame_id: " << frame << '\n';
      }
      pcl::PCDWriter writer;
      if (writer.writeBinary(file, output) < 0) {
        throw std::runtime_error("Cannot write fused PCD");
      }
      file.close();
      if (!file) {
        throw std::runtime_error("Cannot finish writing fused PCD");
      }
      fs::rename(temporary, directory / "fused.pcd");
      temporary.clear();
      response.status = true;
      response.cloud_id = relative.generic_string() + "/fused";
      response.message = "Fused " + std::to_string(inputs.size()) + " files: " +
        std::to_string(voxels.input_points) + " input points -> " + std::to_string(output.width) +
        " voxels (leaf_size=" + std::to_string(leaf_size) + " m)";
    } catch (const std::exception &error) {
      response.message = error.what();
      RCLCPP_WARN(get_logger(), "Fusion failed: %s", error.what());
    }
    if (!temporary.empty()) {
      std::error_code ignored;
      fs::remove(temporary, ignored);
    }
  }

  fs::path jobs_folder_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Service<srv::FusePointClouds>::SharedPtr server_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<preentend_perception::FusePointCloudsService>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("fuse_point_clouds_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

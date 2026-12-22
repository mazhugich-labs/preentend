#include "cloud_input.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>

namespace preentend_perception::cloud_input
{
InputCloud read_input(const std::filesystem::path &path)
{
  pcl::PCLPointCloud2 cloud;
  if (pcl::io::loadPCDFile(path.string(), cloud) < 0) {
    throw std::invalid_argument("Cannot read fused.pcd");
  }
  if (cloud.point_step == 0 || cloud.row_step < uint64_t{cloud.width} * cloud.point_step ||
    cloud.data.size() < uint64_t{cloud.height} * cloud.row_step)
  {
    throw std::invalid_argument("fused.pcd has an invalid point layout");
  }
  const uint16_t endian_test = 1;
  if (cloud.is_bigendian != (*reinterpret_cast<const uint8_t *>(&endian_test) == 0)) {
    throw std::invalid_argument("PCD endianness does not match this host");
  }
  std::array<pcl::PCLPointField, 3> fields;
  const std::array<std::string, 3> axes = {"x", "y", "z"};
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
      [&](const auto &candidate) {return candidate.name == axes[i];});
    if (field == cloud.fields.end() || field->count != 1 ||
      (field->datatype != pcl::PCLPointField::FLOAT32 && field->datatype != pcl::PCLPointField::FLOAT64))
    {
      throw std::invalid_argument("fused.pcd requires scalar float32 or float64 XYZ fields");
    }
    const size_t size = field->datatype == pcl::PCLPointField::FLOAT32 ? 4 : 8;
    if (uint64_t{field->offset} + size > cloud.point_step) {
      throw std::invalid_argument("XYZ fields exceed PCD point_step");
    }
    fields[i] = *field;
  }
  InputCloud input;
  input.points.reserve(static_cast<size_t>(cloud.width) * cloud.height);
  for (size_t row = 0; row < cloud.height; ++row) {
    for (size_t column = 0; column < cloud.width; ++column) {
      const auto *record = cloud.data.data() + row * cloud.row_step + column * cloud.point_step;
      Point3 point;
      for (size_t axis = 0; axis < 3; ++axis) {
        if (fields[axis].datatype == pcl::PCLPointField::FLOAT32) {
          float value;
          std::memcpy(&value, record + fields[axis].offset, sizeof(value));
          point[axis] = value;
        } else {
          std::memcpy(&point[axis], record + fields[axis].offset, sizeof(double));
        }
      }
      if (std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);})) {
        input.points.push_back(point);
      }
    }
  }
  if (input.points.empty()) {
    throw std::invalid_argument("fused.pcd contains no finite XYZ points");
  }
  std::ifstream header(path, std::ios::binary);
  std::string line;
  while (std::getline(header, line)) {
    if (line.rfind("# frame_id:", 0) == 0) {
      std::istringstream(line.substr(11)) >> input.frame;
    }
    std::string keyword;
    std::istringstream(line) >> keyword;
    if (keyword == "DATA") {
      break;
    }
  }
  return input;
}

}  // namespace preentend_perception::cloud_input

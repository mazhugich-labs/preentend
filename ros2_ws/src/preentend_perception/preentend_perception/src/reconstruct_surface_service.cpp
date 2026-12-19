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
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/surface_reconstruction.hpp"
#include "preentend_perception/srv/reconstruct_surface.hpp"

namespace preentend_perception
{
namespace fs = std::filesystem;

struct InputCloud
{
  std::vector<Point3> points;
  std::string frame;
};

static InputCloud read_input(const fs::path &path)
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

static void validate_mesh(const TriangleMesh &mesh)
{
  if (mesh.vertices.empty() || mesh.triangles.empty() ||
    mesh.vertices.size() > std::numeric_limits<uint32_t>::max())
  {
    throw std::runtime_error("Reconstruction returned an empty or oversized mesh");
  }
  for (const auto &point : mesh.vertices) {
    if (!std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);})) {
      throw std::runtime_error("Reconstruction returned a nonfinite mesh vertex");
    }
  }
  for (const auto &triangle : mesh.triangles) {
    if (std::any_of(triangle.begin(), triangle.end(),
      [&](uint32_t index) {return index >= mesh.vertices.size();}) ||
      triangle[0] == triangle[1] || triangle[1] == triangle[2] || triangle[2] == triangle[0])
    {
      throw std::runtime_error("Reconstruction returned invalid triangle indices");
    }
  }
}

template<typename T> static void write_little(std::ostream &output, T value)
{
  std::array<char, sizeof(T)> bytes;
  std::memcpy(bytes.data(), &value, sizeof(value));
  const uint16_t endian_test = 1;
  if (*reinterpret_cast<const uint8_t *>(&endian_test) == 0) {
    std::reverse(bytes.begin(), bytes.end());
  }
  output.write(bytes.data(), bytes.size());
}

static void write_ply(const fs::path &path, const TriangleMesh &mesh, const std::string &frame)
{
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  output << "ply\nformat binary_little_endian 1.0\n";
  if (!frame.empty()) {
    output << "comment frame_id: " << frame << '\n';
  }
  output << "element vertex " << mesh.vertices.size() << "\n"
    "property double x\nproperty double y\nproperty double z\n"
    "element face " << mesh.triangles.size() << "\n"
    "property list uchar uint vertex_indices\nend_header\n";
  for (const auto &point : mesh.vertices) {
    for (const auto value : point) {
      write_little(output, value);
    }
  }
  for (const auto &triangle : mesh.triangles) {
    output.put(static_cast<char>(3));
    for (const auto index : triangle) {
      write_little(output, index);
    }
  }
  output.close();
  if (!output) {
    throw std::runtime_error("Cannot finish writing mesh.ply");
  }
}

class ReconstructSurfaceService : public rclcpp::Node
{
public:
  ReconstructSurfaceService() : Node("reconstruct_surface_service"),
    loader_("preentend_perception", "preentend_perception::SurfaceReconstruction")
  {
    auto folder = declare_parameter<std::string>("jobs_folder", "~/preentend_jobs");
    plugin_name_ = declare_parameter<std::string>(
      "algorithm_plugin", "preentend_perception/CgalAlphaWrapping");
    if (folder.empty() || plugin_name_.empty()) {
      throw std::invalid_argument("jobs_folder and algorithm_plugin must not be empty");
    }
    if (folder.rfind("~/", 0) == 0) {
      const auto *home = std::getenv("HOME");
      if (!home) {
        throw std::invalid_argument("Cannot expand jobs_folder: HOME is unset");
      }
      folder = std::string(home) + folder.substr(1);
    }
    jobs_folder_ = fs::weakly_canonical(fs::absolute(folder));
    algorithm_ = loader_.createSharedInstance(plugin_name_);
    algorithm_->configure(*this, "algorithm");
    server_ = create_service<srv::ReconstructSurface>("reconstruct_surface",
      [this](const std::shared_ptr<srv::ReconstructSurface::Request> request,
      std::shared_ptr<srv::ReconstructSurface::Response> response) {reconstruct(*request, *response);});
    RCLCPP_INFO(get_logger(), "Reconstructing scans in %s using plugin %s",
      jobs_folder_.c_str(), plugin_name_.c_str());
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  void reconstruct(const srv::ReconstructSurface::Request &request,
    srv::ReconstructSurface::Response &response)
  {
    response.status = false;
    response.mesh_id.clear();
    fs::path temporary;
    try {
      const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
      if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
        throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
      }
      const fs::path relative = fs::path(request.job_id) / request.scan_id;
      const auto directory = jobs_folder_ / relative;
      const auto input_file = directory / "fused.pcd";
      if (!inside_jobs(directory) || !inside_jobs(input_file)) {
        throw std::invalid_argument("Scan or fused.pcd escapes jobs_folder through a symlink");
      }
      if (!fs::is_regular_file(input_file)) {
        throw std::invalid_argument("Input fused.pcd does not exist: " + relative.string());
      }
      const auto input = read_input(input_file);
      RCLCPP_INFO(get_logger(), "Reconstructing %s: %zu finite points, plugin %s",
        relative.c_str(), input.points.size(), plugin_name_.c_str());
      const auto mesh = algorithm_->reconstruct(input.points);
      validate_mesh(mesh);
      auto pattern = (directory / ".mesh-XXXXXX").string();
      const int descriptor = mkstemp(pattern.data());
      if (descriptor < 0) {
        throw std::runtime_error("Cannot create temporary mesh in scan directory");
      }
      temporary = pattern;
      close(descriptor);
      write_ply(temporary, mesh, input.frame);
      fs::rename(temporary, directory / "mesh.ply");
      temporary.clear();
      response.status = true;
      response.mesh_id = relative.generic_string() + "/mesh";
      response.message = "Reconstructed " + std::to_string(input.points.size()) +
        " finite points using " + plugin_name_ + ": " + std::to_string(mesh.vertices.size()) +
        " vertices, " + std::to_string(mesh.triangles.size()) + " triangles";
    } catch (const std::exception &error) {
      response.message = error.what();
      RCLCPP_WARN(get_logger(), "Reconstruction failed: %s", error.what());
    }
    if (!temporary.empty()) {
      std::error_code ignored;
      fs::remove(temporary, ignored);
    }
  }

  fs::path jobs_folder_;
  std::string plugin_name_;
  // The algorithm instance must be destroyed before its library loader.
  pluginlib::ClassLoader<SurfaceReconstruction> loader_;
  std::shared_ptr<SurfaceReconstruction> algorithm_;
  rclcpp::Service<srv::ReconstructSurface>::SharedPtr server_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<preentend_perception::ReconstructSurfaceService>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("reconstruct_surface_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

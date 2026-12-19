#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>

#include <openvdb/openvdb.h>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include "mesh_to_sdf/mesh_input.hpp"
#include "preentend_perception/srv/mesh_to_sdf.hpp"

namespace preentend_perception
{
namespace fs = std::filesystem;

class MeshToSdfService : public rclcpp::Node
{
public:
  MeshToSdfService() : Node("mesh_to_sdf_service")
  {
    rcl_interfaces::msg::ParameterDescriptor folder_descriptor;
    folder_descriptor.read_only = true;
    folder_descriptor.description = "Job storage directory; configured at startup";
    auto folder = declare_parameter<std::string>("jobs_folder", "~/preentend_jobs", folder_descriptor);
    if (folder.empty()) {
      throw std::invalid_argument("jobs_folder must not be empty");
    }
    if (folder.rfind("~/", 0) == 0) {
      const auto *home = std::getenv("HOME");
      if (!home) {
        throw std::invalid_argument("Cannot expand jobs_folder: HOME is unset");
      }
      folder = std::string(home) + folder.substr(1);
    }
    jobs_folder_ = fs::weakly_canonical(fs::absolute(folder));
    validate_setting("voxel_size", declare_parameter<double>("voxel_size", .01));
    validate_setting("exterior_band_width", declare_parameter<double>("exterior_band_width", 3.));
    validate_setting("interior_band_width", declare_parameter<double>("interior_band_width", 3.));
    parameter_callback_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        try {
          for (const auto &parameter : parameters) {
            if (parameter.get_name() == "voxel_size" || parameter.get_name() == "exterior_band_width" ||
                parameter.get_name() == "interior_band_width") {
              if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
                throw std::invalid_argument(parameter.get_name() + " must be a double");
              }
              validate_setting(parameter.get_name(), parameter.as_double());
            }
          }
        } catch (const std::exception &error) {
          result.successful = false;
          result.reason = error.what();
        }
        return result;
      });
    openvdb::initialize();
    server_ = create_service<srv::MeshToSdf>("mesh_to_sdf",
      [this](const std::shared_ptr<srv::MeshToSdf::Request> request,
      std::shared_ptr<srv::MeshToSdf::Response> response) {convert(*request, *response);});
    RCLCPP_INFO(get_logger(), "Converting scan meshes to OpenVDB SDFs in %s", jobs_folder_.c_str());
  }

private:
  static void validate_setting(const std::string &name, double value)
  {
    if (!std::isfinite(value) || value <= 0. || value > std::numeric_limits<float>::max() ||
        static_cast<float>(value) == 0. || (name != "voxel_size" && value < 1.)) {
      throw std::invalid_argument(name + (name == "voxel_size" ?
        " must be a positive finite length representable as float (metres)" :
        " must be a finite float-representable band width of at least one voxel"));
    }
  }

  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  void convert(const srv::MeshToSdf::Request &request, srv::MeshToSdf::Response &response)
  {
    response.status = false;
    response.sdf_id.clear();
    fs::path temporary;
    try {
      const auto parameters = get_parameters({"voxel_size", "exterior_band_width", "interior_band_width"});
      const mesh_to_sdf::Settings settings{parameters[0].as_double(), parameters[1].as_double(),
        parameters[2].as_double()};
      for (const double band : {settings.exterior_band_width, settings.interior_band_width}) {
        const double distance = settings.voxel_size * band;
        if (!std::isfinite(distance) || distance > std::numeric_limits<float>::max() ||
            static_cast<float>(distance) == 0.) {
          throw std::invalid_argument("voxel_size times band width exceeds the float distance range");
        }
      }
      const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
      if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
        throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
      }
      const fs::path relative = fs::path(request.job_id) / request.scan_id;
      const auto directory = jobs_folder_ / relative;
      const auto input_file = directory / "mesh.ply";
      if (!inside_jobs(directory) || !inside_jobs(input_file)) {
        throw std::invalid_argument("Scan or mesh.ply escapes jobs_folder through a symlink");
      }
      if (!fs::is_regular_file(input_file)) {
        throw std::invalid_argument("Input mesh.ply does not exist: " + relative.string());
      }
      const auto mesh = mesh_to_sdf::read_mesh(input_file);
      RCLCPP_INFO(get_logger(), "Converting %s: %zu vertices, %zu triangles, voxel_size=%.6g m",
        relative.c_str(), mesh.vertices.size(), mesh.triangles.size(), settings.voxel_size);
      auto pattern = (directory / ".sdf-XXXXXX").string();
      const int descriptor = mkstemp(pattern.data());
      if (descriptor < 0) {
        throw std::runtime_error("Cannot create temporary SDF in scan directory");
      }
      temporary = pattern;
      close(descriptor);
      const auto count = mesh_to_sdf::write_sdf(mesh, settings, relative.generic_string() + "/mesh", temporary);
      if (fs::file_size(temporary) == 0) {
        throw std::runtime_error("OpenVDB produced an empty file");
      }
      fs::rename(temporary, directory / "sdf.vdb");
      temporary.clear();
      response.status = true;
      response.sdf_id = relative.generic_string() + "/sdf";
      response.message = "Converted " + std::to_string(mesh.triangles.size()) +
        " triangles to " + std::to_string(count) + " active SDF voxels (voxel_size=" +
        std::to_string(settings.voxel_size) + " m)";
    } catch (const std::exception &error) {
      response.message = error.what();
      RCLCPP_WARN(get_logger(), "Mesh-to-SDF conversion failed: %s", error.what());
    }
    if (!temporary.empty()) {
      std::error_code ignored;
      fs::remove(temporary, ignored);
    }
  }

  fs::path jobs_folder_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::Service<srv::MeshToSdf>::SharedPtr server_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<preentend_perception::MeshToSdfService>());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("mesh_to_sdf_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

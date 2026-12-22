#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include "mesh_segmentation/segmentation.hpp"
#include "preentend_perception/srv/mesh_segmentation.hpp"

namespace preentend_perception
{
namespace fs = std::filesystem;
namespace
{
struct WorkDirectory
{
  explicit WorkDirectory(const fs::path &directory)
  {
    auto pattern = (directory / ".mesh-segmentation-XXXXXX").string();
    if (!mkdtemp(pattern.data())) {throw std::runtime_error("Cannot create segmentation work directory");}
    path = pattern;
  }
  ~WorkDirectory() {std::error_code ignored; fs::remove_all(path, ignored);}
  WorkDirectory(const WorkDirectory &) = delete;
  WorkDirectory &operator=(const WorkDirectory &) = delete;
  fs::path path;
};

// Stage both outputs before replacing either. Restore the previous pair on an IO failure.
void publish_pair(const fs::path &work, const std::array<fs::path, 2> &outputs)
{
  std::array<bool, 2> existed{}, replaced{};
  for (size_t i = 0; i < 2; ++i) {
    existed[i] = fs::exists(outputs[i]);
    if (existed[i]) {fs::create_hard_link(outputs[i], work / ("backup_" + std::to_string(i)));}
  }
  try {
    for (size_t i = 0; i < 2; ++i) {
      fs::rename(work / ("robot_" + std::to_string(i+1) + "_mesh.ply"), outputs[i]);
      replaced[i] = true;
    }
  } catch (...) {
    const auto error = std::current_exception();
    for (size_t i = 0; i < 2; ++i) {
      if (!replaced[i]) {continue;}
      if (existed[i]) {fs::rename(work / ("backup_" + std::to_string(i)), outputs[i]);}
      else {fs::remove(outputs[i]);}
    }
    std::rethrow_exception(error);
  }
}
}

class MeshSegmentationService : public rclcpp::Node
{
public:
  MeshSegmentationService() : Node("mesh_segmentation_service")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    auto folder = declare_parameter<std::string>("jobs_folder", "~/preentend_jobs", startup);
    if (folder.empty()) {throw std::invalid_argument("jobs_folder must not be empty");}
    if (folder.rfind("~/", 0) == 0) {
      const auto *home = std::getenv("HOME");
      if (!home) {throw std::invalid_argument("Cannot expand jobs_folder: HOME is unset");}
      folder = std::string(home) + folder.substr(1);
    }
    jobs_folder_ = fs::weakly_canonical(fs::absolute(folder));
    input_filename_ = declare_parameter<std::string>("input_filename", "mesh.ply", startup);
    if (!std::regex_match(input_filename_, std::regex("[A-Za-z0-9_-][A-Za-z0-9_.-]*\\.ply")) ||
      input_filename_ == "robot_1_mesh.ply" || input_filename_ == "robot_2_mesh.ply")
    {
      throw std::invalid_argument("input_filename must be a nonhidden .ply filename distinct from outputs");
    }
    auto direction = [&](const std::string &name, const std::vector<double> &initial) {
        auto value = declare_parameter<std::vector<double>>(name, initial, startup);
        if (value.size() != 3) {throw std::invalid_argument(name + " must contain three coordinates");}
        const double norm = std::hypot(value[0], value[1], value[2]);
        if (!std::isfinite(norm) || norm <= 0.) {
          throw std::invalid_argument(name + " must be a finite nonzero vector");
        }
        return std::array<double, 3>{value[0]/norm, value[1]/norm, value[2]/norm};
      };
    settings_.up = direction("up_direction", {0., 0., 1.});
    settings_.robot_1_side = direction("robot_1_side_direction", {0., 1., 0.});
    double alignment = 0.;
    for (size_t i = 0; i < 3; ++i) {alignment += settings_.up[i]*settings_.robot_1_side[i];}
    if (std::abs(alignment) > 1.-1.e-10) {
      throw std::invalid_argument("robot_1_side_direction must not be parallel to up_direction");
    }
    settings_.minimum_axis_ratio = declare_parameter<double>("minimum_axis_ratio", 1.1, startup);
    settings_.plane_tolerance = declare_parameter<double>("plane_tolerance", 1.e-9, startup);
    if (!std::isfinite(settings_.minimum_axis_ratio) || settings_.minimum_axis_ratio <= 1.) {
      throw std::invalid_argument("minimum_axis_ratio must be finite and greater than 1");
    }
    if (!std::isfinite(settings_.plane_tolerance) || settings_.plane_tolerance <= 0.) {
      throw std::invalid_argument("plane_tolerance must be finite and positive");
    }
    server_ = create_service<srv::MeshSegmentation>("mesh_segmentation",
      [this](const std::shared_ptr<srv::MeshSegmentation::Request> request,
      std::shared_ptr<srv::MeshSegmentation::Response> response) {process(*request, *response);});
    RCLCPP_INFO(get_logger(), "Mesh segmentation ready: %s (%s)", jobs_folder_.c_str(), input_filename_.c_str());
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  void process(const srv::MeshSegmentation::Request &request, srv::MeshSegmentation::Response &response)
  {
    response.status = false;
    response.mesh_ids.clear();
    try {
      const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
      if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
        throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
      }
      const fs::path relative = fs::path(request.job_id) / request.scan_id;
      const auto directory = jobs_folder_ / relative;
      const auto input_file = directory / input_filename_;
      const std::array<fs::path, 2> outputs{directory / "robot_1_mesh.ply", directory / "robot_2_mesh.ply"};
      if (!inside_jobs(directory) || !inside_jobs(input_file)) {
        throw std::invalid_argument("Scan/mesh escapes jobs_folder");
      }
      if (!fs::is_regular_file(input_file)) {throw std::invalid_argument("Input mesh does not exist: " + input_file.string());}
      for (const auto &output : outputs) {
        if (fs::is_symlink(output) || (fs::exists(output) && !fs::is_regular_file(output))) {
          throw std::invalid_argument("Output must be a regular file, not a symlink or directory");
        }
      }
      const auto input = mesh_segmentation::read_mesh(input_file);
      const auto result = mesh_segmentation::split(input, settings_);
      WorkDirectory work(directory);
      for (size_t i = 0; i < 2; ++i) {
        mesh_extraction::write_ply(work.path / outputs[i].filename(), result.meshes[i],
          (relative / fs::path(input_filename_).stem()).generic_string(), "source_mesh");
      }
      if (!rclcpp::ok()) {throw std::runtime_error("Segmentation interrupted by ROS shutdown");}
      // Prepare the full response before committing any output files.
      std::vector<std::string> ids;
      for (const auto &output : outputs) {ids.push_back((relative / output.stem()).generic_string());}
      const auto &p = result.plane_origin, &n = result.plane_normal;
      const std::string message = "Split exterior surface; plane origin [" + std::to_string(p[0]) + ", " +
        std::to_string(p[1]) + ", " + std::to_string(p[2]) + "], normal toward robot 1 [" +
        std::to_string(n[0]) + ", " + std::to_string(n[1]) + ", " + std::to_string(n[2]) + "]";
      publish_pair(work.path, outputs);
      response.mesh_ids = std::move(ids);
      response.message = message;
      response.status = true;
    } catch (const std::exception &error) {
      response.mesh_ids.clear();
      response.message = error.what();
      RCLCPP_WARN(get_logger(), "Mesh segmentation failed: %s", error.what());
    }
  }

  fs::path jobs_folder_;
  std::string input_filename_;
  mesh_segmentation::Settings settings_;
  rclcpp::Service<srv::MeshSegmentation>::SharedPtr server_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {rclcpp::spin(std::make_shared<preentend_perception::MeshSegmentationService>());}
  catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("mesh_segmentation_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

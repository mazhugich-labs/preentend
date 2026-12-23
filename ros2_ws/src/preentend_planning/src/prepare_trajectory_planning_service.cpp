#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include "mesh_geometry.hpp"
#include "preentend_planning/srv/prepare_trajectory_planning.hpp"

namespace preentend_planning
{
namespace fs = std::filesystem;

class PrepareTrajectoryPlanningService : public rclcpp::Node
{
public:
  PrepareTrajectoryPlanningService() : Node("prepare_trajectory_planning_service")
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
    mesh_frame_ = declare_parameter<std::string>("mesh_frame", "base_link", startup);
    if (mesh_frame_.empty() || mesh_frame_.find_first_of(" \t\r\n") != std::string::npos) {
      throw std::invalid_argument("mesh_frame must be a nonempty frame ID without whitespace");
    }
    auto direction = [&](const std::string &name, const std::vector<double> &initial) {
        const auto value = declare_parameter<std::vector<double>>(name, initial, startup);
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
    settings_.minimum_box_extent = declare_parameter<double>("minimum_box_extent", 1.e-6, startup);
    if (!std::isfinite(settings_.minimum_axis_ratio) || settings_.minimum_axis_ratio <= 1.) {
      throw std::invalid_argument("minimum_axis_ratio must be finite and greater than 1");
    }
    if (!std::isfinite(settings_.minimum_box_extent) || settings_.minimum_box_extent <= 0.) {
      throw std::invalid_argument("minimum_box_extent must be finite and positive");
    }
    server_ = create_service<srv::PrepareTrajectoryPlanning>("prepare_trajectory_planning",
      [this](const std::shared_ptr<srv::PrepareTrajectoryPlanning::Request> request,
      std::shared_ptr<srv::PrepareTrajectoryPlanning::Response> response) {process(*request, *response);});
    RCLCPP_INFO(get_logger(), "Trajectory planning preparation ready: %s", jobs_folder_.c_str());
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  void process(const srv::PrepareTrajectoryPlanning::Request &request,
    srv::PrepareTrajectoryPlanning::Response &response)
  {
    response.status = false;
    try {
      const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
      if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
        throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
      }
      const auto directory = jobs_folder_ / request.job_id / request.scan_id;
      const auto input_file = directory / "mesh.ply";
      if (!inside_jobs(directory) || !inside_jobs(input_file)) {
        throw std::invalid_argument("Scan/mesh escapes jobs_folder");
      }
      if (!fs::is_regular_file(input_file)) {throw std::invalid_argument("Input mesh.ply does not exist: " + input_file.string());}
      const auto mesh = read_mesh(input_file);
      const auto geometry = fit_geometry(mesh, settings_);
      response.header.frame_id = mesh.frame.empty() ? mesh_frame_ : mesh.frame;
      response.header.stamp = now();
      response.bbox_pose.position.x = response.plane_origin.x = geometry.center[0];
      response.bbox_pose.position.y = response.plane_origin.y = geometry.center[1];
      response.bbox_pose.position.z = response.plane_origin.z = geometry.center[2];
      response.bbox_pose.orientation.x = geometry.orientation[0];
      response.bbox_pose.orientation.y = geometry.orientation[1];
      response.bbox_pose.orientation.z = geometry.orientation[2];
      response.bbox_pose.orientation.w = geometry.orientation[3];
      response.bbox_size.x = geometry.size[0];
      response.bbox_size.y = geometry.size[1];
      response.bbox_size.z = geometry.size[2];
      response.plane_normal.x = geometry.normal[0];
      response.plane_normal.y = geometry.normal[1];
      response.plane_normal.z = geometry.normal[2];
      response.plane_offset = geometry.offset;
      response.message = "Computed oriented bounding box and longitudinal separating plane";
      response.status = true;
    } catch (const std::exception &error) {
      response.message = error.what();
      RCLCPP_WARN(get_logger(), "Trajectory planning preparation failed: %s", error.what());
    }
  }

  fs::path jobs_folder_;
  std::string mesh_frame_;
  Settings settings_;
  rclcpp::Service<srv::PrepareTrajectoryPlanning>::SharedPtr server_;
};
}  // namespace preentend_planning

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {rclcpp::spin(std::make_shared<preentend_planning::PrepareTrajectoryPlanningService>());}
  catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("prepare_trajectory_planning_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

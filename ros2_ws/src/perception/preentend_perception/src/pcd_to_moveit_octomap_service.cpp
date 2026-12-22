#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>

#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/rclcpp.hpp>
#include "preentend_perception/srv/add_pcd_to_moveit_octomap.hpp"
#include "preentend_perception/srv/remove_pcd_from_moveit_octomap.hpp"

namespace preentend_perception
{
namespace fs = std::filesystem;
using ApplyScene = moveit_msgs::srv::ApplyPlanningScene;
using Add = srv::AddPcdToMoveitOctomap;
using Remove = srv::RemovePcdFromMoveitOctomap;

class PcdToMoveitOctomapService : public rclcpp::Node
{
public:
  PcdToMoveitOctomapService() : Node("pcd_to_moveit_octomap_service")
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    auto folder = declare_parameter<std::string>("jobs_folder", "~/preentend_jobs", descriptor);
    fallback_frame_ = declare_parameter<std::string>("cloud_frame", "base_link", descriptor);
    resolution_ = declare_parameter<double>("resolution", .05, descriptor);
    const double timeout = declare_parameter<double>("service_timeout", 5., descriptor);
    const auto endpoint = declare_parameter<std::string>(
      "apply_planning_scene_service", "/apply_planning_scene", descriptor);
    if (folder.empty() || fallback_frame_.empty() || endpoint.empty()) {
      throw std::invalid_argument("jobs_folder, cloud_frame and apply_planning_scene_service must not be empty");
    }
    if (!std::isfinite(resolution_) || resolution_ <= 0. || !std::isfinite(1. / resolution_) ||
        resolution_ > std::numeric_limits<float>::max() / 65536.) {
      throw std::invalid_argument("resolution must be positive, finite and within OctoMap numeric range");
    }
    if (!std::isfinite(timeout) || timeout <= 0. || timeout > 3600.) {
      throw std::invalid_argument("service_timeout must be finite and in (0, 3600] seconds");
    }
    timeout_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout));
    if (folder.rfind("~/", 0) == 0) {
      const auto *home = std::getenv("HOME");
      if (!home) {throw std::invalid_argument("Cannot expand jobs_folder: HOME is unset");}
      folder = std::string(home) + folder.substr(1);
    }
    jobs_folder_ = fs::weakly_canonical(fs::absolute(folder));
    client_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    client_ = create_client<ApplyScene>(endpoint, rclcpp::ServicesQoS(), client_group_);
    // Both servers share the default mutually exclusive callback group. The
    // separate client group and second executor thread handle MoveIt replies.
    add_ = create_service<Add>("pcd_to_moveit_octomap/add",
      [this](const std::shared_ptr<Add::Request> request, std::shared_ptr<Add::Response> response) {
        try {
          settle_pending();
          if (blocked_) {throw std::runtime_error("An OctoMap is already added; call remove successfully before another add");}
          auto update = make_add(*request);
          send(update, true);
          response->status = true;
          response->message = "Added OctoMap from " + request->job_id + "/" + request->scan_id + "/fused.pcd";
        } catch (const std::exception &error) {response->status = false; response->message = error.what();}
      });
    remove_ = create_service<Remove>("pcd_to_moveit_octomap/remove",
      [this](const std::shared_ptr<Remove::Request>, std::shared_ptr<Remove::Response> response) {
        try {
          settle_pending();
          auto update = diff();
          // A diff with an empty ID leaves MoveIt's map unchanged. A nonempty
          // ID and empty data explicitly clear only its OctoMap world object.
          update->scene.world.octomap.octomap.id = "OcTree";
          update->scene.world.octomap.octomap.resolution = resolution_;
          update->scene.world.octomap.octomap.binary = true;
          send(update, false);
          response->status = true;
          response->message = "Removed planning-scene OctoMap; another add is allowed";
        } catch (const std::exception &error) {response->status = false; response->message = error.what();}
      });
    RCLCPP_INFO(get_logger(), "OctoMap add/remove services ready; scans in %s, resolution %.6g m",
      jobs_folder_.c_str(), resolution_);
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  std::shared_ptr<ApplyScene::Request> diff() const
  {
    auto update = std::make_shared<ApplyScene::Request>();
    update->scene.is_diff = true;
    update->scene.robot_state.is_diff = true;
    update->scene.world.octomap.origin.orientation.w = 1.;
    return update;
  }

  std::shared_ptr<ApplyScene::Request> make_add(const Add::Request &request)
  {
    const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
    if (!std::regex_match(request.job_id, identifier) || !std::regex_match(request.scan_id, identifier)) {
      throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
    }
    const auto directory = jobs_folder_ / request.job_id / request.scan_id;
    const auto path = directory / "fused.pcd";
    if (!inside_jobs(directory) || !inside_jobs(path)) {
      throw std::invalid_argument("Scan or fused.pcd escapes jobs_folder through a symlink");
    }
    if (!fs::is_regular_file(path)) {throw std::invalid_argument("Input fused.pcd does not exist");}
    pcl::PCLPointCloud2 cloud;
    if (pcl::io::loadPCDFile(path.string(), cloud) < 0) {throw std::invalid_argument("Cannot read fused.pcd");}
    if (cloud.point_step == 0 || cloud.row_step < uint64_t{cloud.width} * cloud.point_step ||
        cloud.data.size() < uint64_t{cloud.height} * cloud.row_step) {
      throw std::invalid_argument("fused.pcd has an invalid point layout");
    }
    const uint16_t endian_test = 1;
    if (cloud.is_bigendian != (*reinterpret_cast<const uint8_t *>(&endian_test) == 0)) {
      throw std::invalid_argument("PCD endianness does not match this host");
    }
    std::array<pcl::PCLPointField, 3> fields;
    const std::array<std::string, 3> names{"x", "y", "z"};
    for (size_t axis = 0; axis < 3; ++axis) {
      const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
        [&](const auto &candidate) {return candidate.name == names[axis];});
      if (field == cloud.fields.end() || field->count != 1 ||
          (field->datatype != pcl::PCLPointField::FLOAT32 && field->datatype != pcl::PCLPointField::FLOAT64) ||
          uint64_t{field->offset} + (field->datatype == pcl::PCLPointField::FLOAT32 ? 4 : 8) > cloud.point_step) {
        throw std::invalid_argument("fused.pcd requires valid scalar float32 or float64 XYZ fields");
      }
      fields[axis] = *field;
    }
    std::string frame = fallback_frame_;
    std::ifstream header(path, std::ios::binary);
    std::string line;
    while (std::getline(header, line)) {
      if (line.rfind("# frame_id:", 0) == 0) {
        if (!(std::istringstream(line.substr(11)) >> frame)) {
          throw std::invalid_argument("fused.pcd has an empty frame_id comment");
        }
      }
      std::string keyword;
      std::istringstream(line) >> keyword;
      if (keyword == "DATA") {break;}
    }
    octomap::OcTree tree(resolution_);
    size_t finite_points = 0;
    for (size_t row = 0; row < cloud.height; ++row) {
      for (size_t column = 0; column < cloud.width; ++column) {
        if (!rclcpp::ok()) {throw std::runtime_error("PCD to OctoMap interrupted by ROS shutdown");}
        const auto *record = cloud.data.data() + row * cloud.row_step + column * cloud.point_step;
        std::array<double, 3> point;
        for (size_t axis = 0; axis < 3; ++axis) {
          if (fields[axis].datatype == pcl::PCLPointField::FLOAT32) {
            float value;
            std::memcpy(&value, record + fields[axis].offset, sizeof(value));
            point[axis] = value;
          } else {std::memcpy(&point[axis], record + fields[axis].offset, sizeof(double));}
        }
        if (!std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);})) {continue;}
        octomap::OcTreeKey key;
        const double bound = resolution_ * 32768.;
        if (std::any_of(point.begin(), point.end(), [bound](double value) {return std::abs(value) >= bound;}) ||
            !tree.coordToKeyChecked(point[0], point[1], point[2], key)) {
          throw std::invalid_argument("Finite XYZ point exceeds OctoMap coordinate range for resolution");
        }
        tree.setNodeValue(key, tree.getClampingThresMaxLog(), true);
        ++finite_points;
      }
    }
    if (finite_points == 0) {throw std::invalid_argument("fused.pcd contains no finite XYZ points");}
    tree.updateInnerOccupancy();
    tree.toMaxLikelihood();
    tree.prune();
    auto update = diff();
    auto &map = update->scene.world.octomap;
    if (!octomap_msgs::binaryMapToMsg(tree, map.octomap) || map.octomap.data.empty()) {
      throw std::runtime_error("Could not serialize occupied OctoMap");
    }
    map.header.frame_id = frame;
    map.octomap.header.frame_id = frame;
    RCLCPP_INFO(get_logger(), "Read %zu finite points, built %zu occupied leaves in frame %s",
      finite_points, tree.getNumLeafNodes(), frame.c_str());
    return update;
  }

  void finish_pending()
  {
    bool success;
    try {success = pending_->get()->success;}
    catch (...) {pending_.reset(); throw;}
    pending_.reset();
    if (success) {blocked_ = pending_add_;}
    else {
      blocked_ = pending_previous_blocked_;
      throw std::runtime_error("MoveIt rejected the OctoMap update");
    }
  }

  void settle_pending()
  {
    if (!pending_) {return;}
    if (pending_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      throw std::runtime_error("Previous MoveIt OctoMap update is still pending; retry remove after its reply arrives");
    }
    finish_pending();
  }

  void send(const std::shared_ptr<ApplyScene::Request> &update, bool adding)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout_;
    if (!client_->wait_for_service(timeout_)) {
      throw std::runtime_error("MoveIt service unavailable: " + std::string(client_->get_service_name()));
    }
    pending_add_ = adding;
    pending_previous_blocked_ = blocked_;
    // Keep an uncertain update locked, including a timed-out removal. Retain
    // its future so a later clear cannot race a still-running add (or vice versa).
    blocked_ = true;
    pending_.emplace(client_->async_send_request(update));
    if (pending_->wait_until(deadline) != std::future_status::ready) {
      throw std::runtime_error("MoveIt OctoMap update timed out; result is unknown and further updates are blocked until its reply");
    }
    finish_pending();
  }

  fs::path jobs_folder_;
  std::string fallback_frame_;
  double resolution_;
  bool blocked_ = false, pending_add_ = false, pending_previous_blocked_ = false;
  std::chrono::steady_clock::duration timeout_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<ApplyScene>::SharedPtr client_;
  std::optional<rclcpp::Client<ApplyScene>::FutureAndRequestId> pending_;
  rclcpp::Service<Add>::SharedPtr add_;
  rclcpp::Service<Remove>::SharedPtr remove_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<preentend_perception::PcdToMoveitOctomapService>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("pcd_to_moveit_octomap_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

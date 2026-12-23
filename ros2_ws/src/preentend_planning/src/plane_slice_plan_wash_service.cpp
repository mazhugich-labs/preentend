#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>
#include <thread>
#include <limits>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "wash_paths/path_geometry.hpp"
#include "preentend_planning/srv/plane_slice_plan_wash.hpp"
#include "preentend_planning/srv/prepare_trajectory_planning.hpp"
#include "preentend_planning/srv/start_wash_path_plan.hpp"
#include "preentend_planning/srv/read_wash_paths.hpp"
#include "preentend_planning/srv/clear_wash_path_plan.hpp"
#include <preentend_perception/srv/collision_configs.hpp>

namespace preentend_planning
{
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

class PlaneSlicePlanWashService : public rclcpp::Node
{
  struct Session
  {
    std::string id, job_id, scan_id, state = "running", message = "Preparing wash paths";
    std_msgs::msg::Header header;
    std::vector<std::array<msg::SurfacePath, 2>> pairs;
    std::mutex mutex;
    std::atomic<bool> cancel{false};
    bool divider_attempted = false;
  };
  using CollisionConfigs = preentend_perception::srv::CollisionConfigs;
public:
  ~PlaneSlicePlanWashService() override
  {
    if (session_) {session_->cancel = true;}
    if (worker_.joinable()) {worker_.join();}
  }
  PlaneSlicePlanWashService() : Node("plane_slice_plan_wash_service")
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
    auto positive = [&](const std::string &name, double initial) {
        const auto value = declare_parameter<double>(name, initial, startup);
        if (!std::isfinite(value) || value <= 0.) {throw std::invalid_argument(name + " must be positive and finite");}
        return value;
      };
    options_.y_offset = declare_parameter<double>("y_offset", .05, startup);
    options_.z_offset = declare_parameter<double>("z_offset", .5, startup);
    if (!std::isfinite(options_.y_offset) || options_.y_offset < 0. || !std::isfinite(options_.z_offset)) {
      throw std::invalid_argument("y_offset must be finite and nonnegative; z_offset must be finite");
    }
    const auto &overrides = get_node_parameters_interface()->get_parameter_overrides();
    double legacy_spacing = .03;
    if (overrides.count("sample_spacing")) {
      legacy_spacing = positive("sample_spacing", .03);
      RCLCPP_WARN(get_logger(), "sample_spacing is deprecated; use point_spacing");
    }
    options_.point_spacing = positive("point_spacing", legacy_spacing);
    width_max_ = positive("width_max", .3);
    if (overrides.count("sample_spacing") && overrides.count("point_spacing") &&
      options_.point_spacing != legacy_spacing)
    {
      throw std::invalid_argument("point_spacing and legacy sample_spacing must agree when both are supplied");
    }
    options_.tool_offset = declare_parameter<double>("tool_offset", .1, startup);
    options_.normal_smoothing_radius = declare_parameter<double>("normal_smoothing_radius", .12, startup);
    if (!std::isfinite(options_.tool_offset) || options_.tool_offset < 0. ||
      !std::isfinite(options_.normal_smoothing_radius) || options_.normal_smoothing_radius < 0.)
    {
      throw std::invalid_argument("tool_offset and normal_smoothing_radius must be finite and nonnegative");
    }
    const auto iterations = declare_parameter<int64_t>("normal_smoothing_iterations", 2, startup);
    if (iterations < 0 || iterations > 50) {throw std::invalid_argument("normal_smoothing_iterations must be in [0, 50]");}
    options_.normal_smoothing_iterations = static_cast<size_t>(iterations);
    options_.max_normal_step_angle = positive("max_normal_step_angle", .17453292519943295);
    if (options_.max_normal_step_angle > 3.141592653589793) {throw std::invalid_argument("max_normal_step_angle must not exceed pi radians");}
    options_.heading_blend_threshold = declare_parameter<double>("heading_blend_threshold", .3, startup);
    if (!std::isfinite(options_.heading_blend_threshold) || options_.heading_blend_threshold < 0. || options_.heading_blend_threshold > 1.) {
      throw std::invalid_argument("heading_blend_threshold must be in [0, 1]");
    }
    options_.tool_z_points_to_surface = declare_parameter<bool>("tool_z_points_to_surface", true, startup);
    show_tool_frames_ = declare_parameter<bool>("show_tool_frames", true, startup);
    pose_axis_length_ = positive("pose_axis_length", .06);
    normal_marker_length_ = positive("normal_marker_length", .08);
    const auto stride = declare_parameter<int64_t>("pose_marker_stride", 10, startup);
    if (stride < 1) {throw std::invalid_argument("pose_marker_stride must be positive");}
    pose_marker_stride_ = static_cast<size_t>(stride);
    options_.tolerance = positive("geometry_tolerance", 1.e-7);
    options_.front_at_positive_x = declare_parameter<bool>("front_at_positive_x", true, startup);
    marker_width_ = positive("marker_width", .015);
    timeout_ = positive("preparation_timeout", 10.);
    if (timeout_ > 3600.) {throw std::invalid_argument("preparation_timeout must not exceed 3600 seconds");}
    auto budget = [&](const std::string &name, int64_t initial) {
        const auto value = declare_parameter<int64_t>(name, initial, startup);
        if (value < 2) {throw std::invalid_argument(name + " must be at least 2");}
        return static_cast<size_t>(value);
      };
    options_.max_mesh_faces = budget("max_mesh_faces", 200000);
    options_.max_path_points = budget("max_path_points", 200000);
    options_.max_paths_per_robot = budget("max_paths_per_robot", 128);
    options_.max_reference_faces = budget("max_reference_faces", 25000);
    if (options_.max_paths_per_robot > std::numeric_limits<uint32_t>::max()) {
      throw std::invalid_argument("max_paths_per_robot exceeds the response index limit");
    }
    options_.max_total_path_points = budget("max_total_path_points", 500000);
    const auto preparation = declare_parameter<std::string>("preparation_service", "/prepare_trajectory_planning", startup);
    client_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    preparation_ = create_client<srv::PrepareTrajectoryPlanning>(preparation, rmw_qos_profile_services_default, client_group_);
    apply_divider_ = declare_parameter<bool>("apply_workspace_divider", true, startup);
    divider_config_ = declare_parameter<std::string>("workspace_divider_config", "workspace_divider", startup);
    if (divider_config_.empty()) {throw std::invalid_argument("workspace_divider_config must not be empty");}
    auto divider_padding = [&](const std::string &name) {
        const double value = declare_parameter<double>(name, .5, startup);
        if (!std::isfinite(value) || value < 0.) {throw std::invalid_argument(name+" must be finite and nonnegative");}
        return value;
      };
    divider_padding_x_ = divider_padding("workspace_divider_padding_x");
    divider_padding_z_ = divider_padding("workspace_divider_padding_z");
    collision_timeout_ = positive("collision_config_timeout", 10.);
    apply_configs_ = create_client<CollisionConfigs>(declare_parameter<std::string>(
      "apply_collision_configs_service", "/apply_collision_configs_server", startup), rclcpp::ServicesQoS(), client_group_);
    undo_configs_ = create_client<CollisionConfigs>(declare_parameter<std::string>(
      "undo_collision_configs_service", "/undo_collision_configs_server", startup), rclcpp::ServicesQoS(), client_group_);
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("/planning/wash_paths",
      rclcpp::QoS(1).reliable().transient_local());
    server_ = create_service<srv::PlaneSlicePlanWash>("plane_slice_plan_wash",
      [this](const std::shared_ptr<srv::PlaneSlicePlanWash::Request> request,
      std::shared_ptr<srv::PlaneSlicePlanWash::Response> response) {
        if (session_) {response->message = "Clear the active queue plan before a synchronous request"; return;}
        process(*request, *response);
      });
    start_server_ = create_service<srv::StartWashPathPlan>("plane_slice_plan_wash/start",
      [this](const srv::StartWashPathPlan::Request::SharedPtr request, srv::StartWashPathPlan::Response::SharedPtr response) {
        start_plan(*request, *response);
      });
    read_server_ = create_service<srv::ReadWashPaths>("plane_slice_plan_wash/read",
      [this](const srv::ReadWashPaths::Request::SharedPtr request, srv::ReadWashPaths::Response::SharedPtr response) {
        read_paths(*request, *response);
      });
    clear_server_ = create_service<srv::ClearWashPathPlan>("plane_slice_plan_wash/clear",
      [this](const srv::ClearWashPathPlan::Request::SharedPtr request, srv::ClearWashPathPlan::Response::SharedPtr response) {
        clear_plan(*request, *response);
      });
    RCLCPP_INFO(get_logger(), "Wash surface path planner ready; markers: /planning/wash_paths");
  }

private:
  bool inside_jobs(const fs::path &path) const
  {
    const auto relative = fs::weakly_canonical(path).lexically_relative(jobs_folder_);
    return !relative.empty() && *relative.begin() != "..";
  }

  Geometry prepared_geometry(const srv::PrepareTrajectoryPlanning::Response &response,
    const std::string &frame) const
  {
    if (!response.status) {throw std::runtime_error("Preparation failed: " + response.message);}
    if (response.header.frame_id != frame) {throw std::invalid_argument("Mesh/preparation frames differ; check jobs_folder and mesh_frame in both configs");}
    const auto &p = response.bbox_pose.position, &origin = response.plane_origin;
    const auto &q = response.bbox_pose.orientation;
    const auto &size = response.bbox_size, &normal = response.plane_normal;
    const Eigen::Vector3d center(p.x, p.y, p.z), extents(size.x, size.y, size.z);
    const Eigen::Vector3d n(normal.x, normal.y, normal.z), o(origin.x, origin.y, origin.z);
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!center.allFinite() || !extents.allFinite() || (extents.array() <= 0.).any() ||
      !rotation.coeffs().allFinite() || std::abs(rotation.norm()-1.) > 1.e-6 ||
      !n.allFinite() || !o.allFinite() || !std::isfinite(response.plane_offset))
    {
      throw std::invalid_argument("Preparation returned invalid box or plane parameters");
    }
    rotation.normalize();
    if ((rotation.toRotationMatrix().col(1)-n).norm() > 1.e-6 ||
      std::abs(n.dot(o-center)) > 10.*options_.tolerance ||
      std::abs(n.dot(center)+response.plane_offset) > 10.*options_.tolerance)
    {
      throw std::invalid_argument("Preparation plane does not bisect its box along the expected Y axis");
    }
    return {{p.x, p.y, p.z}, {rotation.x(), rotation.y(), rotation.z(), rotation.w()},
      {size.x, size.y, size.z}, {normal.x, normal.y, normal.z}, response.plane_offset};
  }

  void publish_markers(const std_msgs::msg::Header &header,
    const std::vector<msg::SurfacePath> &paths,
    const std::vector<msg::PathSpacing> &spacing = {})
  {
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);
    std::array<uint32_t, 3> last_index{};
    for (const auto &path : paths) {
      if (path.robot_id <= 2) {last_index[path.robot_id] = std::max(last_index[path.robot_id], path.index);}
    }
    for (size_t i = 0; i < paths.size(); ++i) {
      const auto &path = paths[i];
      visualization_msgs::msg::Marker line;
      line.header = header;
      line.header.stamp = rclcpp::Time(0);
      line.frame_locked = true;
      line.ns = "robot_" + std::to_string(path.robot_id) + "/" + path.name;
      line.id = static_cast<int>(2*i);
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = visualization_msgs::msg::Marker::ADD;
      line.pose.orientation.w = 1.;
      line.scale.x = marker_width_;
      line.color.a = 1.;
      const float progress = path.robot_id <= 2 && last_index[path.robot_id] > 0 ?
        float(path.index)/last_index[path.robot_id] : 0.f;
      line.color.r = .1f + .9f*progress;
      line.color.g = path.robot_id == 1 ? .9f : .45f;
      line.color.b = (.2f + (path.robot_id == 2 ? .8f : 0.f))*(1.f-progress) + .1f*progress;
      for (const auto &pose : path.tool_poses) {line.points.push_back(pose.position);}
      array.markers.push_back(line);
      line.id += 1;
      line.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      line.scale.x = line.scale.y = line.scale.z = 3.*marker_width_;
      line.points = {path.tool_poses.front().position, path.tool_poses.back().position};
      array.markers.push_back(std::move(line));
      if (show_tool_frames_) {
        std::array<visualization_msgs::msg::Marker, 4> frames;
        for (size_t axis = 0; axis < frames.size(); ++axis) {
          auto &frame = frames[axis];
          frame.header = header;
          frame.header.stamp = rclcpp::Time(0);
          frame.frame_locked = true;
          frame.ns = "robot_" + std::to_string(path.robot_id) + "/" + path.name +
            (axis < 3 ? "/tool_axis_" + std::string(1, char('x'+axis)) : "/surface_normals");
          frame.id = 0;
          frame.type = visualization_msgs::msg::Marker::LINE_LIST;
          frame.action = visualization_msgs::msg::Marker::ADD;
          frame.pose.orientation.w = 1.;
          frame.scale.x = marker_width_*.3;
          frame.color.a = 1.;
          frame.color.r = axis == 0 || axis == 3 ? 1.f : 0.f;
          frame.color.g = axis == 1 || axis == 3 ? 1.f : 0.f;
          frame.color.b = axis == 2 || axis == 3 ? 1.f : 0.f;
        }
        for (size_t j = 0; j < path.tool_poses.size(); j += pose_marker_stride_) {
          const auto &pose = path.tool_poses[j];
          const auto &q = pose.orientation;
          const auto axes = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
          for (size_t axis = 0; axis < frames.size(); ++axis) {
            geometry_msgs::msg::Point origin = axis < 3 ? pose.position : path.points[j];
            const Eigen::Vector3d direction = axis < 3 ? Eigen::Vector3d(axes.col(axis)) :
              Eigen::Vector3d(path.normals[j].x, path.normals[j].y, path.normals[j].z);
            geometry_msgs::msg::Point tip = origin;
            const double length = axis < 3 ? pose_axis_length_ : normal_marker_length_;
            tip.x += length*direction.x(); tip.y += length*direction.y(); tip.z += length*direction.z();
            frames[axis].points.push_back(origin);
            frames[axis].points.push_back(tip);
          }
        }
        for (auto &frame : frames) {array.markers.push_back(std::move(frame));}
      }
    }
    for (const auto &info : spacing) {
      visualization_msgs::msg::Marker samples;
      samples.header = header;
      samples.header.stamp = rclcpp::Time(0);
      samples.frame_locked = true;
      samples.ns = "robot_" + std::to_string(info.robot_id) + "/spacing_samples";
      samples.id = 0;
      samples.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      samples.action = visualization_msgs::msg::Marker::ADD;
      samples.pose.orientation.w = 1.;
      samples.scale.x = samples.scale.y = samples.scale.z = 3.*marker_width_;
      samples.color.r = samples.color.g = samples.color.b = samples.color.a = 1.;
      samples.points = info.sample_points;
      array.markers.push_back(std::move(samples));
    }
    if (rclcpp::ok()) {markers_->publish(array);}
  }

  static msg::SurfacePath path_message(const wash_paths::Curve &curve)
  {
    msg::SurfacePath path;
    path.robot_id = static_cast<uint8_t>(curve.robot_id);
    path.name = curve.name;
    path.length = curve.length;
    path.tool_length = curve.tool_length;
    for (size_t i = 0; i < curve.tool_points.size(); ++i) {
      geometry_msgs::msg::Vector3 normal;
      normal.x = curve.normals[i][0]; normal.y = curve.normals[i][1]; normal.z = curve.normals[i][2];
      path.normals.push_back(normal);
      geometry_msgs::msg::Pose pose;
      pose.position.x = curve.tool_points[i][0]; pose.position.y = curve.tool_points[i][1]; pose.position.z = curve.tool_points[i][2];
      pose.orientation.x = curve.orientations[i][0]; pose.orientation.y = curve.orientations[i][1];
      pose.orientation.z = curve.orientations[i][2]; pose.orientation.w = curve.orientations[i][3];
      path.tool_poses.push_back(pose);
    }
    path.index = static_cast<uint32_t>(curve.index);
    path.reference_distance = curve.reference_distance;
    path.plane_normal.x = curve.plane_normal[0];
    path.plane_normal.y = curve.plane_normal[1];
    path.plane_normal.z = curve.plane_normal[2];
    path.plane_offset = curve.plane_offset;
    for (const auto &p : curve.points) {
      geometry_msgs::msg::Point point;
      point.x = p[0]; point.y = p[1]; point.z = p[2];
      path.points.push_back(point);
    }
    return path;
  }

  void process(const srv::PlaneSlicePlanWash::Request &request, srv::PlaneSlicePlanWash::Response &response,
    const std::shared_ptr<Session> &session = {})
  {
    response.status = false;
    response.paths.clear();
    response.spacing.clear();
    try {
      validate_request(request.job_id, request.scan_id);
      const auto directory = jobs_folder_ / request.job_id / request.scan_id;
      const auto input_file = directory / "mesh.ply";
      if (!inside_jobs(directory) || !inside_jobs(input_file) || !fs::is_regular_file(input_file)) {
        throw std::invalid_argument("Input mesh.ply is missing or escapes jobs_folder");
      }
      const auto modified = fs::last_write_time(input_file);
      const auto bytes = fs::file_size(input_file);
      const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(timeout_));
      const auto remaining = deadline-Clock::now();
      if (remaining <= Clock::duration::zero() || !preparation_->wait_for_service(remaining)) {
        throw std::runtime_error("Planning preparation service is unavailable");
      }
      auto preparation_request = std::make_shared<srv::PrepareTrajectoryPlanning::Request>();
      preparation_request->job_id = request.job_id;
      preparation_request->scan_id = request.scan_id;
      auto future = preparation_->async_send_request(preparation_request);
      while (future.wait_for(std::chrono::milliseconds(25)) != std::future_status::ready) {
        if (Clock::now() >= deadline || (session && (session->cancel || !rclcpp::ok()))) {
          preparation_->remove_pending_request(future);
          throw std::runtime_error(session && session->cancel ? "Wash path production canceled" : "Planning preparation timed out");
        }
      }
      const auto prepared = future.get();
      if (!prepared->status) {throw std::runtime_error("Preparation failed: " + prepared->message);}
      if (!inside_jobs(input_file)) {throw std::invalid_argument("Input mesh path changed outside jobs_folder");}
      const auto mesh = read_mesh(input_file);
      if (fs::last_write_time(input_file) != modified || fs::file_size(input_file) != bytes) {
        throw std::runtime_error("mesh.ply changed while preparing this request; retry with a stable scan");
      }
      const auto geometry = prepared_geometry(*prepared, mesh.frame.empty() ? mesh_frame_ : mesh.frame);
      response.header = prepared->header;
      response.header.stamp = now();
      auto checkpoint = [&]() {
          if (session && (session->cancel || !rclcpp::ok())) {throw std::runtime_error("Wash path production canceled");}
        };
      checkpoint();
      if (session) {
        {std::lock_guard<std::mutex> lock(session->mutex); session->header = response.header;}
        if (apply_divider_) {update_divider(session, true, prepared.get());}
      }
      checkpoint();
      auto last_visualization = Clock::now();
      const auto planned = wash_paths::plan(mesh, geometry, options_, width_max_,
        [&](const std::array<wash_paths::Curve, 2> &pair) {
          checkpoint();
          std::array<msg::SurfacePath, 2> paths{path_message(pair[0]), path_message(pair[1])};
          if (session) {
            std::lock_guard<std::mutex> lock(session->mutex);
            session->pairs.push_back(paths);
            session->message = "Producing matching wash path pairs";
          }
          for (auto &path : paths) {response.paths.push_back(std::move(path));}
          if (session && Clock::now()-last_visualization > std::chrono::milliseconds(200)) {
            publish_markers(response.header, response.paths);
            last_visualization = Clock::now();
          }
        }, checkpoint);
      for (const auto &spacing : planned.spacing) {
        msg::PathSpacing info;
        info.robot_id = static_cast<uint8_t>(spacing.robot_id);
        info.reference_length = spacing.reference_length;
        info.interval_count = static_cast<uint32_t>(spacing.interval_count);
        info.spacing = spacing.spacing;
        for (const auto &p : spacing.sample_points) {
          geometry_msgs::msg::Point point;
          point.x = p[0]; point.y = p[1]; point.z = p[2];
          info.sample_points.push_back(point);
        }
        response.spacing.push_back(std::move(info));
      }
      publish_markers(response.header, response.paths, response.spacing);
      response.message = "Planned section paths and offset tool poses with smoothed normals and equal reference-surface spacing";
      response.status = true;
    } catch (const std::exception &error) {
      response.paths.clear();
      response.spacing.clear();
      response.header = std_msgs::msg::Header();
      response.message = error.what();
      publish_markers(response.header, {});
      RCLCPP_WARN(get_logger(), "Wash path planning failed: %s", error.what());
    }
  }

  static void validate_request(const std::string &job, const std::string &scan)
  {
    const std::regex identifier("[A-Za-z0-9_-][A-Za-z0-9_.-]*");
    if (!std::regex_match(job, identifier) || !std::regex_match(scan, identifier)) {
      throw std::invalid_argument("job_id and scan_id must be nonempty path components without separators");
    }
  }

  void update_divider(const std::shared_ptr<Session> &session, bool apply,
    const srv::PrepareTrajectoryPlanning::Response *prepared = nullptr)
  {
    auto client = apply ? apply_configs_ : undo_configs_;
    const auto deadline = Clock::now()+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(collision_timeout_));
    if (!client->wait_for_service(deadline-Clock::now())) {
      throw std::runtime_error("Collision config service unavailable: " + std::string(client->get_service_name()));
    }
    auto request = std::make_shared<CollisionConfigs::Request>();
    request->config_names = {divider_config_};
    if (apply) {
      request->use_reference_pose = true;
      request->reference_frame = prepared->header.frame_id;
      request->reference_pose = prepared->bbox_pose;
      request->use_plane_size = true;
      request->plane_length = prepared->bbox_size.x+2.*divider_padding_x_;
      request->plane_width = prepared->bbox_size.z+divider_padding_z_;
      // Extend X symmetrically and Z upward only, keeping the bbox bottom fixed.
      const auto &q = prepared->bbox_pose.orientation;
      const Eigen::Vector3d shift = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix().col(2)*
        (.5*divider_padding_z_);
      request->reference_pose.position.x += shift.x();
      request->reference_pose.position.y += shift.y();
      request->reference_pose.position.z += shift.z();
      // A sent update may succeed even if its acknowledgement is lost.
      session->divider_attempted = true;
    }
    auto future = client->async_send_request(request);
    if (future.wait_until(deadline) != std::future_status::ready) {
      client->remove_pending_request(future);
      throw std::runtime_error("Collision config update timed out; divider result unknown; clear this plan before retrying");
    }
    const auto response = future.get();
    if (!response->success) {
      if (apply && response->message.find("unknown") == std::string::npos) {session->divider_attempted = false;}
      throw std::runtime_error("Collision config update failed: " + response->message);
    }
    session->divider_attempted = apply;
  }

  void start_plan(const srv::StartWashPathPlan::Request &request, srv::StartWashPathPlan::Response &response)
  {
    if (session_) {response.message = "A plan already exists; clear it before starting another"; return;}
    try {
      validate_request(request.job_id, request.scan_id);
      auto session = std::make_shared<Session>();
      session->job_id = request.job_id;
      session->scan_id = request.scan_id;
      session->id = std::to_string(std::chrono::system_clock::now().time_since_epoch().count())+
        "_"+std::to_string(++session_sequence_);
      srv::PlaneSlicePlanWash::Request input;
      input.job_id = request.job_id; input.scan_id = request.scan_id;
      publish_markers({}, {});
      session_ = session;
      worker_ = std::thread([this, session, input]() {
        srv::PlaneSlicePlanWash::Response result;
        process(input, result, session);
        std::lock_guard<std::mutex> lock(session->mutex);
        session->state = session->cancel ? "canceled" : (result.status ? "completed" : "failed");
        session->message = session->cancel ? "Wash path production canceled" : result.message;
      });
      response.status = true;
      response.plan_id = session->id;
      response.message = "Accepted; poll the replayable per-robot path queues";
    } catch (const std::exception &error) {
      session_.reset();
      response.message = error.what();
    }
  }

  void read_paths(const srv::ReadWashPaths::Request &request, srv::ReadWashPaths::Response &response)
  {
    if (!session_ || (request.plan_id != session_->id && !(request.plan_id.empty() && request.robot_id == 0))) {
      response.message = "Unknown plan_id"; return;
    }
    if (request.robot_id > 3 || (request.robot_id != 0 && (request.max_paths == 0 || request.max_paths > 128))) {
      response.message = "robot_id must be 0 (status), 1, 2 or 3 (pairs); batch size must be in [1,128]"; return;
    }
    std::lock_guard<std::mutex> lock(session_->mutex);
    response.plan_id = session_->id;
    response.job_id = session_->job_id;
    response.scan_id = session_->scan_id;
    response.state = session_->state;
    response.message = session_->message;
    response.header = session_->header;
    response.robot_1_count = session_->pairs.size();
    response.robot_2_count = session_->pairs.size();
    const bool terminal = session_->state != "running";
    response.finished = terminal;
    response.status = session_->state == "running" || session_->state == "completed";
    if (request.robot_id == 0 || !response.status) {return;}
    const auto &pairs = session_->pairs;
    if (request.cursor > pairs.size()) {response.status = false; response.message = "Cursor exceeds available queue tail"; return;}
    const size_t end = std::min(pairs.size(), size_t(request.cursor)+request.max_paths);
    for (size_t i = request.cursor; i < end; ++i) {
      if (request.robot_id == 3) {response.paths.insert(response.paths.end(), pairs[i].begin(), pairs[i].end());}
      else {response.paths.push_back(pairs[i][request.robot_id-1]);}
    }
    response.next_cursor = static_cast<uint32_t>(end);
    response.finished = terminal && end == pairs.size();
  }

  void clear_plan(const srv::ClearWashPathPlan::Request &request, srv::ClearWashPathPlan::Response &response)
  {
    if (!session_ || request.plan_id != session_->id) {
      response.status = !request.plan_id.empty() && request.plan_id == last_cleared_id_;
      response.message = response.status ? "Plan already cleared" : "Unknown plan_id";
      return;
    }
    session_->cancel = true;
    if (worker_.joinable()) {worker_.join();}
    {
      std::lock_guard<std::mutex> lock(session_->mutex);
      session_->state = "canceled";
      session_->message = "Cleanup pending; this session is no longer usable";
    }
    try {
      if (session_->divider_attempted) {update_divider(session_, false);}
      last_cleared_id_ = session_->id;
      session_.reset();
      publish_markers({}, {});
      response.status = true;
      response.message = "Production stopped, divider removed, and queues cleared";
    } catch (const std::exception &error) {
      // Retain the session and its ownership token for a cleanup retry.
      response.message = error.what();
      std::lock_guard<std::mutex> lock(session_->mutex);
      session_->message = response.message;
    }
  }

  fs::path jobs_folder_;
  std::string mesh_frame_, divider_config_, last_cleared_id_;
  bool apply_divider_;
  double collision_timeout_, divider_padding_x_, divider_padding_z_;
  std::shared_ptr<Session> session_;
  std::thread worker_;
  uint64_t session_sequence_ = 0;
  rclcpp::Client<CollisionConfigs>::SharedPtr apply_configs_, undo_configs_;
  rclcpp::Service<srv::StartWashPathPlan>::SharedPtr start_server_;
  rclcpp::Service<srv::ReadWashPaths>::SharedPtr read_server_;
  rclcpp::Service<srv::ClearWashPathPlan>::SharedPtr clear_server_;
  wash_paths::Options options_;
  double marker_width_, timeout_, pose_axis_length_, normal_marker_length_, width_max_;
  size_t pose_marker_stride_;
  bool show_tool_frames_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<srv::PrepareTrajectoryPlanning>::SharedPtr preparation_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::Service<srv::PlaneSlicePlanWash>::SharedPtr server_;
};
}  // namespace preentend_planning

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<preentend_planning::PlaneSlicePlanWashService>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("plane_slice_plan_wash_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

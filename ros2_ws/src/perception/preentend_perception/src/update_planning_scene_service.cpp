#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <yaml-cpp/yaml.h>

#include "preentend_perception/srv/collision_configs.hpp"

namespace preentend_perception
{
using CollisionConfigs = srv::CollisionConfigs;
using CollisionObject = moveit_msgs::msg::CollisionObject;
using ApplyPlanningScene = moveit_msgs::srv::ApplyPlanningScene;

class UpdatePlanningSceneService : public rclcpp::Node
{
public:
  UpdatePlanningSceneService() : Node("update_planning_scene_service")
  {
    const auto config_file = declare_parameter<std::string>("collision_configs_file",
      ament_index_cpp::get_package_share_directory("preentend_perception") +
      "/config/collision_configs.yaml");
    const auto moveit_service = declare_parameter<std::string>(
      "apply_planning_scene_service", "/apply_planning_scene");
    const double timeout = declare_parameter<double>("service_timeout", 5.0);
    if (!std::isfinite(timeout) || timeout <= 0.0) {
      throw std::invalid_argument("service_timeout must be positive and finite");
    }
    timeout_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeout));
    load_configs(config_file);

    // Service callbacks serialize updates. MoveIt's replies run on a separate
    // group/thread so waiting for an acknowledgement cannot deadlock the node.
    client_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    scene_client_ = create_client<ApplyPlanningScene>(
      moveit_service, rclcpp::ServicesQoS(), client_group_);
    apply_server_ = create_service<CollisionConfigs>("apply_collision_configs_server",
      [this](const std::shared_ptr<CollisionConfigs::Request> request,
      std::shared_ptr<CollisionConfigs::Response> response) {
        update_scene(*request, *response, CollisionObject::ADD);
      });
    undo_server_ = create_service<CollisionConfigs>("undo_collision_configs_server",
      [this](const std::shared_ptr<CollisionConfigs::Request> request,
      std::shared_ptr<CollisionConfigs::Response> response) {
        update_scene(*request, *response, CollisionObject::REMOVE);
      });
    RCLCPP_INFO(get_logger(), "Loaded %zu collision configs: %s", configs_.size(),
      available_configs().c_str());
    RCLCPP_INFO(get_logger(), "Collision config services: %s (apply), %s (undo)",
      apply_server_->get_service_name(), undo_server_->get_service_name());
  }

private:
  template<size_t N>
  static std::array<double, N> numbers(const YAML::Node &node, const std::string &name)
  {
    if (!node.IsSequence() || node.size() != N) {
      throw std::invalid_argument(name + " must contain " + std::to_string(N) + " numbers");
    }
    std::array<double, N> values;
    for (size_t i = 0; i < N; ++i) {
      values[i] = node[i].as<double>();
      if (!std::isfinite(values[i])) {
        throw std::invalid_argument(name + " must contain only finite numbers");
      }
    }
    return values;
  }

  static double positive_number(const YAML::Node &node, const std::string &name)
  {
    if (!node || !node.IsScalar()) {
      throw std::invalid_argument(name + " must be a positive finite number");
    }
    const double value = node.as<double>();
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(name + " must be a positive finite number");
    }
    return value;
  }

  void load_configs(const std::string &file)
  {
    const YAML::Node document = YAML::LoadFile(file);
    const auto configs = document["collision_configs"];
    if (!configs.IsMap() || configs.size() == 0) {
      throw std::invalid_argument(file + ": collision_configs must be a nonempty mapping");
    }
    for (const auto &entry : configs) {
      const auto name = entry.first.as<std::string>();
      try {
        if (name.empty()) {
          throw std::invalid_argument("config name must not be empty");
        }
        const auto definition = entry.second;
        const auto frame = definition["frame"].as<std::string>();
        if (frame.empty()) {
          throw std::invalid_argument("frame must not be empty");
        }
        const auto shapes = definition["shapes"];
        if (!shapes.IsSequence() || shapes.size() == 0) {
          throw std::invalid_argument("shapes must be a nonempty sequence");
        }
        std::vector<CollisionObject> objects;
        for (const auto &shape : shapes) {
          if (shape["type"].as<std::string>() != "plane") {
            throw std::invalid_argument("only shape type 'plane' is supported");
          }
          if (shape["coefficients"]) {
            throw std::invalid_argument(
              "finite planes use length/width and origin/rpy; remove coefficients");
          }
          const double length = positive_number(shape["length"], "plane length");
          const double width = positive_number(shape["width"], "plane width");
          const double thickness = shape["thickness"] ?
            positive_number(shape["thickness"], "plane thickness") : 0.01;
          // A finite rectangular plane is a thin box in its local XY plane.
          shape_msgs::msg::SolidPrimitive plane;
          plane.type = shape_msgs::msg::SolidPrimitive::BOX;
          plane.dimensions = {length, width, thickness};
          geometry_msgs::msg::Pose pose;
          pose.orientation.w = 1.0;
          if (shape["origin"]) {
            const auto origin = numbers<3>(shape["origin"], "plane origin");
            pose.position.x = origin[0];
            pose.position.y = origin[1];
            pose.position.z = origin[2];
          }
          if (shape["rpy"]) {
            const auto rpy = numbers<3>(shape["rpy"], "plane rpy");
            tf2::Quaternion rotation;
            rotation.setRPY(rpy[0], rpy[1], rpy[2]);
            pose.orientation.x = rotation.x();
            pose.orientation.y = rotation.y();
            pose.orientation.z = rotation.z();
            pose.orientation.w = rotation.w();
          }
          // Retain a stable object ID for each plane in the named group.
          CollisionObject object;
          object.id = "preentend/collision_configs/" + encode_name(name) +
            "/plane_" + std::to_string(objects.size());
          object.header.frame_id = frame;
          object.pose.orientation.w = 1.0;
          object.operation = CollisionObject::ADD;
          object.primitives.push_back(plane);
          object.primitive_poses.push_back(pose);
          objects.push_back(std::move(object));
        }
        if (!configs_.emplace(name, std::move(objects)).second) {
          throw std::invalid_argument("duplicate config name");
        }
      } catch (const std::exception &error) {
        throw std::invalid_argument(file + ": config '" + name + "': " + error.what());
      }
    }
  }

  static std::string encode_name(const std::string &name)
  {
    std::string encoded;
    for (char value : name) {
      if (value == '/') {
        encoded += "%2F";
      } else if (value == '%') {
        encoded += "%25";
      } else {
        encoded += value;
      }
    }
    return encoded;
  }

  static std::string join(const std::vector<std::string> &names)
  {
    std::ostringstream stream;
    for (size_t i = 0; i < names.size(); ++i) {
      stream << (i == 0 ? "" : ", ") << names[i];
    }
    return stream.str();
  }

  std::string available_configs() const
  {
    std::vector<std::string> names;
    for (const auto &entry : configs_) {
      names.push_back(entry.first);
    }
    return join(names);
  }

  void update_scene(const CollisionConfigs::Request &request,
    CollisionConfigs::Response &response, uint8_t operation)
  {
    response.success = false;
    if (request.config_names.empty()) {
      response.message = "config_names must not be empty. Available: " + available_configs();
      return;
    }
    std::set<std::string> seen;
    std::vector<std::string> names;
    std::vector<std::string> unknown;
    for (const auto &name : request.config_names) {
      if (seen.insert(name).second) {
        names.push_back(name);
        if (configs_.count(name) == 0) {
          unknown.push_back(name);
        }
      }
    }
    if (!unknown.empty()) {
      response.message = "Unknown collision config(s): " + join(unknown) +
        ". Available: " + available_configs();
      return;
    }

    if (operation == CollisionObject::ADD && request.use_reference_pose) {
      const auto &p = request.reference_pose.position;
      const auto &q = request.reference_pose.orientation;
      const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
      if (request.reference_frame.empty() ||
        request.reference_frame.find_first_of(" \t\r\n") != std::string::npos ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || std::abs(norm - 1.) > 1.e-6)
      {
        response.message = "reference_frame and a finite, normalized reference_pose are required";
        return;
      }
    }
    if (operation == CollisionObject::ADD && request.use_plane_size &&
      (!std::isfinite(request.plane_length) || request.plane_length <= 0. ||
      !std::isfinite(request.plane_width) || request.plane_width <= 0.))
    {
      response.message = "plane_length and plane_width must be positive and finite";
      return;
    }

    auto update = std::make_shared<ApplyPlanningScene::Request>();
    update->scene.is_diff = true;
    update->scene.robot_state.is_diff = true;
    for (const auto &name : names) {
      for (const auto &object : configs_.at(name)) {
        if (operation == CollisionObject::ADD) {
          update->scene.world.collision_objects.push_back(object);
          if (request.use_reference_pose) {
            auto &placed = update->scene.world.collision_objects.back();
            placed.header.frame_id = request.reference_frame;
            placed.pose = request.reference_pose;
          }
          if (request.use_plane_size) {
            for (auto &plane : update->scene.world.collision_objects.back().primitives) {
              plane.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = request.plane_length;
              plane.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = request.plane_width;
            }
          }
        } else {
          CollisionObject removal;
          removal.id = object.id;
          removal.operation = CollisionObject::REMOVE;
          update->scene.world.collision_objects.push_back(removal);
        }
      }
    }

    try {
      const auto deadline = std::chrono::steady_clock::now() + timeout_;
      if (!scene_client_->wait_for_service(timeout_)) {
        response.message = "MoveIt service unavailable: " + std::string(scene_client_->get_service_name());
        return;
      }
      auto future = scene_client_->async_send_request(update);
      if (future.wait_until(deadline) != std::future_status::ready) {
        scene_client_->remove_pending_request(future.request_id);
        response.message = "MoveIt scene update timed out; scene result is unknown";
        return;
      }
      if (!future.get()->success) {
        response.message = "MoveIt rejected collision configs: " + join(names);
        return;
      }
      response.success = true;
      response.message = std::string(operation == CollisionObject::ADD ? "Applied: " : "Undone: ") +
        join(names);
    } catch (const std::exception &error) {
      response.message = "MoveIt scene update failed: " + std::string(error.what());
    }
  }

  std::map<std::string, std::vector<CollisionObject>> configs_;
  std::chrono::steady_clock::duration timeout_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<ApplyPlanningScene>::SharedPtr scene_client_;
  rclcpp::Service<CollisionConfigs>::SharedPtr apply_server_;
  rclcpp::Service<CollisionConfigs>::SharedPtr undo_server_;
};
}  // namespace preentend_perception

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<preentend_perception::UpdatePlanningSceneService>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("update_planning_scene_service"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}

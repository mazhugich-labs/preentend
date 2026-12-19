#include <preentend_orchestrator/srv/list_cars.hpp>
#include <preentend_orchestrator/srv/spawn_car.hpp>
#include <preentend_orchestrator/msg/orchestrator_status.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/scene.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <regex>

namespace preentend_orchestrator
{
namespace fs = std::filesystem;
using Trigger = std_srvs::srv::Trigger;
class CarManager : public rclcpp::Node
{
public:
  CarManager() : Node("preentend_car_manager"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    const auto world = setting<std::string>("world_name", "preentend_world");
    if (!std::regex_match(world, std::regex("[A-Za-z0-9_-]+")))
      throw std::runtime_error("Invalid Gazebo world_name");
    prefix_ = "/world/" + world;
    entity_ = setting<std::string>("entity_name", "gazebo_car");
    pose_frame_ = setting<std::string>("pose_frame", "base_link");
    world_frame_ = setting<std::string>("world_frame", "world");
    timeout_ms_ = setting<int>("gazebo_timeout_ms", 2000);
    if (entity_.empty() || pose_frame_.empty() || world_frame_.empty() || timeout_ms_ <= 0 || timeout_ms_ > 30000)
      throw std::runtime_error("Invalid car manager parameters");
    for (const auto* key : {"x", "y", "z", "yaw"})
    {
      pose_[key] = setting<double>(key, 0.);
      if (!std::isfinite(pose_[key])) throw std::runtime_error("Car pose must be finite");
    }
    const auto models = fs::path(setting<std::string>("models_folder",
      ament_index_cpp::get_package_share_directory("car_descriptions") + "/models"));
    for (const auto& entry : fs::directory_iterator(models))
      if (entry.is_directory() && fs::is_regular_file(entry.path() / "model.sdf"))
        cars_[entry.path().filename().string()] = fs::canonical(entry.path() / "model.sdf").string();
    if (cars_.empty()) throw std::runtime_error("No cars found in " + models.string());
    status_ = create_subscription<msg::OrchestratorStatus>("orchestrator/status",
      rclcpp::QoS(1).reliable().transient_local(), [this](const msg::OrchestratorStatus& status) {
        workflow_state_ = status.state;
      });
    list_ = create_service<srv::ListCars>("orchestrator/cars/list",
      [this](srv::ListCars::Request::SharedPtr, srv::ListCars::Response::SharedPtr response) {
        for (const auto& pair : cars_) response->cars.push_back(pair.first);
        try
        {
          const auto existing = sceneCar();
          response->spawned_car = existing.empty() ? pending_entity_ : existing;
          response->status = true;
          response->message = response->spawned_car.empty() ? "No car spawned" : "Car: " + response->spawned_car;
        }
        catch (const std::exception& error) { response->message = error.what(); }
      });
    spawn_ = create_service<srv::SpawnCar>("orchestrator/cars/spawn",
      [this](srv::SpawnCar::Request::SharedPtr request, srv::SpawnCar::Response::SharedPtr response) {
        try
        {
          requireEditable();
          const auto found = cars_.find(request->car);
          if (found == cars_.end()) throw std::runtime_error("Unknown car model: " + request->car);
          const auto existing = sceneCar();
          if (!existing.empty() || !pending_entity_.empty())
            throw std::runtime_error("Delete the existing car before spawning another");
          gz::msgs::EntityFactory factory;
          factory.set_name(entity_);
          factory.set_allow_renaming(false);
          factory.set_sdf_filename(found->second);
          factory.set_relative_to("world");
          tf2::Quaternion rotation;
          rotation.setRPY(0., 0., pose_.at("yaw"));
          tf2::Transform transform(rotation, tf2::Vector3(pose_.at("x"), pose_.at("y"), pose_.at("z")));
          if (pose_frame_ != world_frame_)
          {
            const auto stamped = tf_buffer_.lookupTransform(world_frame_, pose_frame_, tf2::TimePointZero);
            const auto& q = stamped.transform.rotation;
            const auto& t = stamped.transform.translation;
            transform = tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(t.x, t.y, t.z)) * transform;
          }
          auto* pose = factory.mutable_pose();
          pose->mutable_position()->set_x(transform.getOrigin().x());
          pose->mutable_position()->set_y(transform.getOrigin().y());
          pose->mutable_position()->set_z(transform.getOrigin().z());
          pose->mutable_orientation()->set_x(transform.getRotation().x());
          pose->mutable_orientation()->set_y(transform.getRotation().y());
          pose->mutable_orientation()->set_z(transform.getRotation().z());
          pose->mutable_orientation()->set_w(transform.getRotation().w());
          // A timeout may still result in a spawn. Retain the lock until Delete
          // even if the scene has not caught up with this request yet.
          pending_entity_ = entity_;
          mutate("/create", factory);
          response->status = true;
          response->message = "Spawned " + request->car;
        }
        catch (const std::exception& error) { response->message = error.what(); }
      });
    remove_ = create_service<Trigger>("orchestrator/cars/delete",
      [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        try
        {
          requireEditable();
          auto existing = sceneCar();
          if (existing.empty()) existing = pending_entity_;
          if (!existing.empty())
          {
            gz::msgs::Entity entity;
            entity.set_name(existing);
            entity.set_type(gz::msgs::Entity::MODEL);
            mutate("/remove", entity);
          }
          pending_entity_.clear();
          response->success = true;
          response->message = "Car deleted";
        }
        catch (const std::exception& error) { response->message = error.what(); }
      });
  }
private:
  template<class T> T setting(const std::string& name, const T& value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  void requireEditable()
  {
    if (workflow_state_ != "idle" && workflow_state_ != "completed" && workflow_state_ != "failed")
      throw std::runtime_error("Stop and reset the workflow before changing cars");
  }
  std::string sceneCar()
  {
    gz::msgs::Empty request;
    gz::msgs::Scene response;
    bool result = false;
    if (!gazebo_.Request(prefix_ + "/scene/info", request, timeout_ms_, response, result) || !result)
      throw std::runtime_error("Gazebo scene unavailable: " + prefix_ + "/scene/info");
    for (const auto& model : response.model())
      if (model.name() == entity_ || cars_.count(model.name())) return model.name();
    return {};
  }
  template<class Request> void mutate(const std::string& suffix, const Request& request)
  {
    gz::msgs::Boolean response;
    bool result = false;
    if (!gazebo_.Request(prefix_ + suffix, request, timeout_ms_, response, result))
      throw std::runtime_error("Gazebo request timed out; result unknown. Check scene and retry Delete");
    if (!result || !response.data()) throw std::runtime_error("Gazebo rejected " + suffix);
  }
  gz::transport::Node gazebo_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::map<std::string, std::string> cars_;
  std::map<std::string, double> pose_;
  std::string prefix_, entity_, pending_entity_, pose_frame_, world_frame_, workflow_state_ = "idle";
  int timeout_ms_;
  rclcpp::Subscription<msg::OrchestratorStatus>::SharedPtr status_;
  rclcpp::Service<srv::ListCars>::SharedPtr list_;
  rclcpp::Service<srv::SpawnCar>::SharedPtr spawn_;
  rclcpp::Service<Trigger>::SharedPtr remove_;
};
}  // namespace preentend_orchestrator

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<preentend_orchestrator::CarManager>());
    rclcpp::shutdown();
    return 0;
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("preentend_car_manager"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}

#include "preentend_orchestrator/bt_nodes.hpp"
#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_ros2/bt_service_node.hpp>
#include <preentend_perception/srv/collision_configs.hpp>
#include <preentend_perception/srv/capture_point_clouds.hpp>
#include <preentend_perception/srv/fuse_point_clouds.hpp>
#include <preentend_perception/srv/surface_reconstruction.hpp>
#include <preentend_perception/srv/add_pcd_to_moveit_octomap.hpp>
#include <preentend_perception/srv/remove_pcd_from_moveit_octomap.hpp>
#include <chrono>
#include <optional>

namespace preentend_orchestrator
{
namespace srv = preentend_perception::srv;

// Freeze progression at a leaf boundary without halting in-flight services.
// Successful responses received during Stop are retained until Resume.
class RunGate : public BT::DecoratorNode
{
public:
  RunGate(const std::string& name, const BT::NodeConfig& config,
          std::shared_ptr<RunContext> context)
    : BT::DecoratorNode(name, config), context_(std::move(context)) {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override
  {
    // A completed Sequence resets child statuses without calling halt() on
    // completed leaves. Start a fresh invocation when a parent resets us.
    if (status() == BT::NodeStatus::IDLE)
    {
      started_ = false;
      result_ = BT::NodeStatus::IDLE;
    }
    setStatus(BT::NodeStatus::RUNNING);
    if (result_ == BT::NodeStatus::IDLE)
    {
      if (!started_ && !context_->allowNew()) return BT::NodeStatus::RUNNING;
      started_ = true;
      const auto result = child_node_->executeTick();
      if (BT::isStatusCompleted(result)) result_ = result;
    }
    if (!context_->allowNew() || result_ == BT::NodeStatus::IDLE)
      return BT::NodeStatus::RUNNING;
    return result_;
  }
  void halt() override
  {
    started_ = false;
    result_ = BT::NodeStatus::IDLE;
    BT::DecoratorNode::halt();
  }
private:
  std::shared_ptr<RunContext> context_;
  bool started_ = false;
  BT::NodeStatus result_ = BT::NodeStatus::IDLE;
};

template<class Service>
class ServiceLeaf : public BT::RosServiceNode<Service>
{
public:
  using Base = BT::RosServiceNode<Service>;
  using Base::Base;
  ServiceLeaf(const std::string& name, const BT::NodeConfig& config,
              const BT::RosNodeParams& params, std::shared_ptr<RunContext> context,
              double discovery_timeout)
    : Base(name, config, params), context_(std::move(context)), discovery_timeout_(discovery_timeout) {}
  BT::NodeStatus tick() override
  {
    if (retry_discovery_)
    {
      if (!context_->allowNew())
      {
        discovery_started_.reset();
        return BT::NodeStatus::RUNNING;
      }
      this->resetStatus();
      retry_discovery_ = false;
    }
    if constexpr (std::is_same_v<Service, srv::CollisionConfigs>)
    {
      if (this->status() == BT::NodeStatus::IDLE &&
          this->template getInput<std::string>("operation").value() == "undo" &&
          this->template getInput<bool>("skip_if_not_applied").value() &&
          !context_->applied_configs.count(this->template getInput<std::string>("config_name").value()))
        return BT::NodeStatus::SUCCESS;
    }
    const auto result = Base::tick();
    if (retry_discovery_) return BT::NodeStatus::RUNNING;
    discovery_started_.reset();
    return result;
  }
  void halt() override
  {
    retry_discovery_ = false;
    discovery_started_.reset();
    Base::halt();
  }
  static BT::PortsList providedPorts()
  {
    BT::PortsList ports;
    if constexpr (std::is_same_v<Service, srv::CollisionConfigs>)
    {
      ports.insert(BT::InputPort<std::string>("config_name", "scan_config"));
      ports.insert(BT::InputPort<std::string>("operation", "apply", "apply or undo; records acknowledged scene state"));
      ports.insert(BT::InputPort<bool>("skip_if_not_applied", false,
        "Skip undo when this process has no acknowledged apply left to clean up"));
    }
    else if constexpr (!std::is_same_v<Service, srv::RemovePcdFromMoveitOctomap>)
    {
      ports.insert(BT::InputPort<std::string>("job_id"));
      ports.insert(BT::InputPort<std::string>("scan_id"));
      if constexpr (std::is_same_v<Service, srv::CapturePointClouds>)
        ports.insert(BT::InputPort<std::string>("capture_id"));
    }
    return Base::providedBasicPorts(ports);
  }
  bool setRequest(typename Base::Request::SharedPtr& request) override
  {
    if constexpr (std::is_same_v<Service, srv::CollisionConfigs>)
    {
      config_name_ = this->template getInput<std::string>("config_name").value();
      config_operation_ = this->template getInput<std::string>("operation").value();
      if (config_operation_ != "apply" && config_operation_ != "undo") return false;
      request->config_names = {config_name_};
    }
    else if constexpr (!std::is_same_v<Service, srv::RemovePcdFromMoveitOctomap>)
    {
      request->job_id = this->template getInput<std::string>("job_id").value();
      request->scan_id = this->template getInput<std::string>("scan_id").value();
      if constexpr (std::is_same_v<Service, srv::CapturePointClouds>)
        request->capture_id = this->template getInput<std::string>("capture_id").value();
    }
    context_->active.insert(this->name());
    return true;
  }
  BT::NodeStatus onResponseReceived(const typename Base::Response::SharedPtr& response) override
  {
    context_->active.erase(this->name());
    bool success;
    if constexpr (std::is_same_v<Service, srv::CollisionConfigs>)
    {
      success = response->success;
      if (success)
      {
        if (config_operation_ == "apply") context_->applied_configs.insert(config_name_);
        else context_->applied_configs.erase(config_name_);
      }
    }
    else success = response->status;
    if (!success) context_->fail(this->name() + ": " + response->message);
    return success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus onFailure(BT::ServiceNodeErrorCode error) override
  {
    context_->active.erase(this->name());
    if (error == BT::SERVICE_UNREACHABLE)
    {
      // The base checks readiness before async_send_request, so retrying
      // discovery here never duplicates a request or its remote side effects.
      if (!discovery_started_) discovery_started_ = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - *discovery_started_).count()
          < discovery_timeout_)
      {
        retry_discovery_ = true;
        return BT::NodeStatus::FAILURE;
      }
    }
    if (error == BT::SERVICE_TIMEOUT)
    {
      // ROS services cannot be canceled. Never permit a new scan or cleanup
      // to race a request whose side effects are still unknown.
      context_->uncertain_service = true;
    }
    context_->fail(this->name() + ": " + BT::toStr(error) +
      (error == BT::SERVICE_TIMEOUT ? "; remote result unknown; restart only after resolving it" : ""));
    return BT::NodeStatus::FAILURE;
  }
private:
  std::shared_ptr<RunContext> context_;
  bool retry_discovery_ = false;
  double discovery_timeout_;
  std::string config_name_, config_operation_;
  std::optional<std::chrono::steady_clock::time_point> discovery_started_;
};

void registerServiceNodes(BT::BehaviorTreeFactory& factory, const BT::RosNodeParams& params,
                          const std::shared_ptr<RunContext>& context, double discovery_timeout)
{
  factory.registerNodeType<RunGate>("RunGate", context);
  factory.registerNodeType<ServiceLeaf<srv::CollisionConfigs>>("CollisionConfigs", params, context, discovery_timeout);
  factory.registerNodeType<ServiceLeaf<srv::CapturePointClouds>>("CapturePointClouds", params, context, discovery_timeout);
  factory.registerNodeType<ServiceLeaf<srv::FusePointClouds>>("FusePointClouds", params, context, discovery_timeout);
  factory.registerNodeType<ServiceLeaf<srv::SurfaceReconstruction>>("SurfaceReconstruction", params, context, discovery_timeout);
  factory.registerNodeType<ServiceLeaf<srv::AddPcdToMoveitOctomap>>("AddOctomap", params, context, discovery_timeout);
  factory.registerNodeType<ServiceLeaf<srv::RemovePcdFromMoveitOctomap>>("RemoveOctomap", params, context, discovery_timeout);
}
}  // namespace preentend_orchestrator

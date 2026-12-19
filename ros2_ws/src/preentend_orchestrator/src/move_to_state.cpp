#include "preentend_orchestrator/bt_nodes.hpp"
#include <behaviortree_ros2/bt_action_node.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <action_msgs/srv/cancel_goal.hpp>
#include <tinyxml2.h>
#include <chrono>
#include <cmath>
#include <future>
#include <optional>

namespace preentend_orchestrator
{
MotionSettings loadStates(const std::string& srdf, MotionSettings settings)
{
  tinyxml2::XMLDocument document;
  if (document.LoadFile(srdf.c_str()) != tinyxml2::XML_SUCCESS)
    throw std::runtime_error("Cannot read SRDF: " + srdf);
  auto* robot = document.FirstChildElement("robot");
  if (!robot) throw std::runtime_error("SRDF has no robot element");
  for (auto* state = robot->FirstChildElement("group_state"); state;
       state = state->NextSiblingElement("group_state"))
  {
    if (!state->Attribute("group", settings.group.c_str())) continue;
    const char* name = state->Attribute("name");
    if (!name || !*name) throw std::runtime_error("Unnamed SRDF group state");
    moveit_msgs::msg::Constraints constraints;
    constraints.name = name;
    std::set<std::string> joints;
    for (auto* joint = state->FirstChildElement("joint"); joint;
         joint = joint->NextSiblingElement("joint"))
    {
      const char* joint_name = joint->Attribute("name");
      const char* text = joint->Attribute("value");
      std::size_t parsed = 0;
      const double value = text ? std::stod(text, &parsed) : NAN;
      if (!joint_name || !*joint_name || !text || parsed != std::string(text).size() ||
          !std::isfinite(value) || !joints.insert(joint_name).second)
        throw std::runtime_error("Invalid scalar joint in SRDF state " + std::string(name));
      moveit_msgs::msg::JointConstraint constraint;
      constraint.joint_name = joint_name;
      constraint.position = value;
      constraint.tolerance_above = settings.joint_tolerance;
      constraint.tolerance_below = settings.joint_tolerance;
      constraint.weight = 1.0;
      constraints.joint_constraints.push_back(constraint);
    }
    if (constraints.joint_constraints.empty() || !settings.states.emplace(name, constraints).second)
      throw std::runtime_error("Empty or duplicate SRDF group state " + std::string(name));
  }
  for (const auto* name : {"viewpoint1", "viewpoint2", "viewpoint3", "viewpoint4", "home"})
    if (!settings.states.count(name)) throw std::runtime_error("Missing SRDF state: " + std::string(name));
  return settings;
}

// Use BehaviorTree.ROS2's action-client registration, ports, callback group and
// executor. Own the goal futures here because its default halt() cannot report
// whether cancellation actually reached a terminal action result.
class MoveToState : public BT::RosActionNode<moveit_msgs::action::MoveGroup>
{
  using Clock = std::chrono::steady_clock;
  using Base = BT::RosActionNode<moveit_msgs::action::MoveGroup>;
public:
  MoveToState(const std::string& name, const BT::NodeConfig& config,
              const BT::RosNodeParams& params, std::shared_ptr<RunContext> context,
              MotionSettings settings)
    : Base(name, config, params), context_(std::move(context)), settings_(std::move(settings)) {}
  static BT::PortsList providedPorts()
  { return providedBasicPorts({BT::InputPort<std::string>("state")}); }
  bool setGoal(Goal& goal) override
  {
    const auto state = getInput<std::string>("state").value();
    const auto found = settings_.states.find(state);
    if (found == settings_.states.end()) return false;
    auto& request = goal.request;
    request.group_name = settings_.group;
    request.pipeline_id = settings_.pipeline;
    request.planner_id = settings_.planner;
    request.start_state.is_diff = true;  // Resume replans from the current state.
    request.goal_constraints = {found->second};
    request.num_planning_attempts = 1;
    request.allowed_planning_time = settings_.planning_time;
    request.max_velocity_scaling_factor = settings_.velocity_scale;
    request.max_acceleration_scaling_factor = settings_.acceleration_scale;
    goal.planning_options.plan_only = false;
    goal.planning_options.planning_scene_diff.is_diff = true;
    goal.planning_options.planning_scene_diff.robot_state.is_diff = true;
    return true;
  }
  BT::NodeStatus onResultReceived(const WrappedResult& result) override
  {
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
        result.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      return BT::NodeStatus::SUCCESS;
    context_->fail(name() + ": MoveGroup failed (code " +
      std::to_string(result.result ? result.result->error_code.val : 0) + ")");
    return BT::NodeStatus::FAILURE;
  }
  BT::NodeStatus tick() override
  {
    setStatus(BT::NodeStatus::RUNNING);
    if (!client_instance_)
      setActionName(getInput<std::string>("action_name").value());
    auto& instance = *client_instance_;
    instance.callback_executor.spin_some();
    if (!pending_)
    {
      if (!context_->allowNew())
      {
        discovery_started_.reset();
        return BT::NodeStatus::RUNNING;
      }
      const auto requested_action = getInput<std::string>("action_name").value();
      if (!requested_action.empty() && requested_action != action_name_)
      {
        setActionName(requested_action);
        discovery_started_.reset();
      }
      Goal goal;
      if (!setGoal(goal))
      {
        context_->fail(name() + ": invalid SRDF state");
        return BT::NodeStatus::FAILURE;
      }
      if (!client_instance_->action_client->action_server_is_ready())
      {
        if (!discovery_started_) discovery_started_ = Clock::now();
        if (Clock::now() - *discovery_started_ > server_timeout_)
        {
          context_->fail(name() + ": MoveGroup action unavailable after discovery timeout");
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      }
      discovery_started_.reset();
      accepted_ = client_instance_->action_client->async_send_goal(goal);
      sent_ = Clock::now();
      pending_ = true;
      cancel_sent_ = false;
      cancel_warning_ = false;
      context_->active.insert(name());
      return BT::NodeStatus::RUNNING;
    }
    if (!handle_ && ready(accepted_))
    {
      handle_ = accepted_.get();
      accepted_ = {};
      if (!handle_)
      {
        finish();
        context_->fail(name() + ": MoveGroup rejected goal");
        return BT::NodeStatus::FAILURE;
      }
      result_ = instance.action_client->async_get_result(handle_);
    }
    const double elapsed = std::chrono::duration<double>(Clock::now() - sent_).count();
    if ((!handle_ && elapsed > double(server_timeout_.count()) / 1000.) ||
        elapsed > settings_.result_timeout)
      context_->fail(name() + ": MoveGroup timed out; waiting for terminal result before continuing");
    if (handle_ && context_->paused && !cancel_sent_ && !ready(result_))
    {
      cancel_ = instance.action_client->async_cancel_goal(handle_);
      cancel_sent_ = true;
      cancel_time_ = Clock::now();
    }
    if (cancel_sent_ && !cancel_warning_ &&
        std::chrono::duration<double>(Clock::now() - cancel_time_).count() > settings_.cancel_timeout)
    {
      cancel_warning_ = true;
      context_->fail(name() + ": cancellation has no terminal result; waiting, Resume disabled");
    }
    if (ready(result_))
    {
      const auto result = result_.get();
      const bool canceled = cancel_sent_ && result.code == rclcpp_action::ResultCode::CANCELED;
      finish();
      if (canceled) return BT::NodeStatus::RUNNING;  // Retain this leaf for Resume.
      return onResultReceived(result);
    }
    return BT::NodeStatus::RUNNING;
  }
  void halt() override
  {
    // The coordinator drains cancellation before halting a tree. Request a
    // stop if a custom tree (or process shutdown) violates that contract.
    if (pending_)
    {
      context_->fail(name() + ": halted before terminal result");
      if (handle_ && !cancel_sent_)
      {
        cancel_ = client_instance_->action_client->async_cancel_goal(handle_);
        cancel_sent_ = true;
      }
    }
    resetStatus();
  }
private:
  template<class T> static bool ready(const std::shared_future<T>& future)
  { return future.valid() && future.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }
  void finish()
  {
    context_->active.erase(name());
    pending_ = false;
    handle_.reset();
    result_ = {};
    accepted_ = {};
    cancel_ = {};
  }
  std::shared_ptr<RunContext> context_;
  MotionSettings settings_;
  bool pending_ = false, cancel_sent_ = false, cancel_warning_ = false;
  Clock::time_point sent_, cancel_time_;
  std::optional<Clock::time_point> discovery_started_;
  std::shared_future<GoalHandle::SharedPtr> accepted_;
  GoalHandle::SharedPtr handle_;
  std::shared_future<WrappedResult> result_;
  std::shared_future<action_msgs::srv::CancelGoal::Response::SharedPtr> cancel_;
};

void registerMotionNode(BT::BehaviorTreeFactory& factory, const BT::RosNodeParams& params,
                        const std::shared_ptr<RunContext>& context,
                        const MotionSettings& settings)
{ factory.registerNodeType<MoveToState>("MoveToState", params, context, settings); }
}  // namespace preentend_orchestrator

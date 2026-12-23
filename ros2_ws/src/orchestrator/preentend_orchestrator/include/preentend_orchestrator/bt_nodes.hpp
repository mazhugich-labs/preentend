#pragma once

#include <map>
#include <set>
#include <string>
#include <memory>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <moveit_msgs/msg/constraints.hpp>

namespace preentend_orchestrator
{
// Accessed only by the orchestrator's single executor thread. ROS BT clients
// use their own callback groups/executors, spun from that same thread.
struct RunContext
{
  bool paused = false;
  bool cleanup = false;
  bool failed = false;
  bool uncertain_service = false;
  std::string message;
  std::string wash_plan_id;  // Retained until acknowledged queue/divider cleanup.
  std::set<std::string> active;
  // Scene state acknowledged by this process, retained across tree resets.
  std::set<std::string> applied_configs;
  bool allowNew() const { return cleanup || !paused; }
  void fail(const std::string& reason)
  {
    if (!failed) message = reason;
    failed = true;
    if (!cleanup) paused = true;
  }
};

struct MotionSettings
{
  std::string group = "preentend";
  std::string pipeline = "ompl";
  std::string planner;
  double planning_time = 10.0;
  double velocity_scale = 0.2;
  double acceleration_scale = 0.2;
  double joint_tolerance = 0.001;
  double result_timeout = 180.0;
  double cancel_timeout = 10.0;
  std::map<std::string, moveit_msgs::msg::Constraints> states;
};

MotionSettings loadStates(const std::string& srdf, MotionSettings settings);
void registerServiceNodes(BT::BehaviorTreeFactory& factory, const BT::RosNodeParams& params,
                          const std::shared_ptr<RunContext>& context,
                          double discovery_timeout = 5.0);
void registerMotionNode(BT::BehaviorTreeFactory& factory, const BT::RosNodeParams& params,
                        const std::shared_ptr<RunContext>& context,
                        const MotionSettings& settings);
}  // namespace preentend_orchestrator

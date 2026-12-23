#include "preentend_orchestrator/bt_nodes.hpp"
#include <preentend_orchestrator/srv/start_scan.hpp>
#include <preentend_orchestrator/msg/orchestrator_status.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <regex>
#include <csignal>
#include <thread>

namespace preentend_orchestrator
{
using Trigger = std_srvs::srv::Trigger;
using StartScan = srv::StartScan;
using Status = msg::OrchestratorStatus;

class Orchestrator : public rclcpp::Node
{
public:
  Orchestrator() : Node("preentend_orchestrator"), context_(std::make_shared<RunContext>()) {}
  void initialize()
  {
    // BehaviorTree.ROS2 service deadlines use the node clock. This is a control
    // process, so leave it on wall time even when Gazebo uses simulated time.
    if (get_parameter("use_sim_time").as_bool())
      throw std::runtime_error("orchestrator must use wall time (use_sim_time=false)");
    const auto share = ament_index_cpp::get_package_share_directory("preentend_orchestrator");
    tree_file_ = setting<std::string>("tree_file", share + "/behavior_trees/scan.xml");
    MotionSettings motion;
    motion.group = setting<std::string>("planning_group", "preentend");
    motion.pipeline = setting<std::string>("planning_pipeline", "ompl");
    motion.planner = setting<std::string>("planner_id", "");
    motion.planning_time = positive("planning_time", 10.);
    motion.velocity_scale = positive("velocity_scale", .2, 1.);
    motion.acceleration_scale = positive("acceleration_scale", .2, 1.);
    motion.joint_tolerance = positive("joint_tolerance", .001);
    motion.result_timeout = positive("motion_timeout", 180.);
    motion.cancel_timeout = positive("cancel_timeout", 10.);
    const auto srdf = setting<std::string>("srdf_file",
      ament_index_cpp::get_package_share_directory("preentend_moveit_config") + "/config/preentend.srdf");
    motion = loadStates(srdf, motion);
    service_timeout_ = positive("service_timeout", 600., 86400.);
    goal_timeout_ = positive("goal_response_timeout", 5., 3600.);
    tick_period_ = positive("tick_period", .02, 1.);
    for (const auto& pair : std::map<std::string, std::string>{
      {"apply_configs", "/apply_collision_configs_server"},
      {"undo_configs", "/undo_collision_configs_server"},
      {"capture", "/capture_point_clouds"}, {"fuse", "/fuse_point_clouds"},
      {"surface_reconstruction", "/surface_reconstruction"},
      {"start_wash_paths", "/plane_slice_plan_wash/start"},
      {"read_wash_paths", "/plane_slice_plan_wash/read"},
      {"clear_wash_paths", "/plane_slice_plan_wash/clear"},
      {"add_octomap", "/pcd_to_moveit_octomap/add"},
      {"remove_octomap", "/pcd_to_moveit_octomap/remove"}, {"move_action", "/move_action"}})
      endpoints_[pair.first] = setting<std::string>("endpoints." + pair.first, pair.second);
    BT::RosNodeParams service_params(shared_from_this());
    service_params.server_timeout = milliseconds(service_timeout_);
    service_params.wait_for_server_timeout = std::chrono::milliseconds(0);
    registerServiceNodes(factory_, service_params, context_, goal_timeout_);
    auto action_params = service_params;
    action_params.default_port_value = endpoints_.at("move_action");
    action_params.server_timeout = milliseconds(goal_timeout_);
    registerMotionNode(factory_, action_params, context_, motion);
    factory_.registerBehaviorTreeFromFile(tree_file_);
    // Parse and validate both trees before exposing control services.
    tree_ = factory_.createTree("Scan", blackboard());
    (void)factory_.createTree("Reset", blackboard());
    tree_.haltTree();
    tree_ = {};
    publisher_ = create_publisher<Status>("orchestrator/status", rclcpp::QoS(1).reliable().transient_local());
    start_ = create_service<StartScan>("orchestrator/start", [this](const StartScan::Request::SharedPtr req,
      StartScan::Response::SharedPtr res) {
        if (state_ != "idle") { res->message = "Reset before starting another scan"; return; }
        const std::regex safe("^[A-Za-z0-9_-][A-Za-z0-9_.-]*$");
        if (!std::regex_match(req->job_id, safe) || !std::regex_match(req->scan_id, safe))
        { res->message = "job_id and scan_id must be safe single path components"; return; }
        job_id_ = req->job_id;
        scan_id_ = req->scan_id;
        clearContext();
        tree_ = factory_.createTree("Scan", blackboard());
        state_ = "running";
        message_ = "Scanning " + job_id_ + "/" + scan_id_;
        res->status = true;
        res->message = message_;
        publish();
      });
    stop_ = command("orchestrator/stop", [this](auto& response) {
      if (state_ != "running") { response.message = "Scan is not running"; return; }
      context_->paused = true;
      state_ = "pausing";
      response.success = true;
      response.message = message_ = "Stopping motion and draining in-flight services";
    });
    resume_ = command("orchestrator/resume", [this](auto& response) {
      if (state_ != "paused") { response.message = "Resume requires an acknowledged Stop"; return; }
      context_->paused = false;
      state_ = "running";
      response.success = true;
      response.message = message_ = "Resuming; interrupted motion will be replanned";
    });
    reset_ = command("orchestrator/reset", [this](auto& response) {
      if (state_ == "resetting" || context_->uncertain_service)
      { response.message = "Reset unavailable: cleanup running or a service result is unknown"; return; }
      context_->paused = true;
      state_ = "resetting";
      response.success = true;
      response.message = message_ = "Reset requested; waiting for active operations before cleanup";
    });
    timer_ = create_wall_timer(milliseconds(tick_period_), [this] { tick(); });
    publish();
  }
  void stopForShutdown()
  {
    context_->paused = true;
    // Called with ROS still alive; never initiate cleanup or another leaf.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!context_->active.empty() && std::chrono::steady_clock::now() < deadline && rclcpp::ok())
    {
      if (tree_.rootNode()) tree_.tickExactlyOnce();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
private:
  template<class T> T setting(const std::string& name, const T& value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  double positive(const std::string& name, double value, double maximum = 1.e6)
  {
    value = setting<double>(name, value);
    if (!std::isfinite(value) || value <= 0. || value > maximum)
      throw std::runtime_error(name + " must be finite and in (0, " + std::to_string(maximum) + "]");
    return value;
  }
  static std::chrono::milliseconds milliseconds(double value)
  { return std::chrono::milliseconds(std::max<int64_t>(1, static_cast<int64_t>(value * 1000.))); }
  template<class Callback> rclcpp::Service<Trigger>::SharedPtr command(const std::string& name, Callback callback)
  {
    return create_service<Trigger>(name, [this, callback](Trigger::Request::SharedPtr,
      Trigger::Response::SharedPtr response) { callback(*response); publish(); });
  }
  BT::Blackboard::Ptr blackboard()
  {
    auto result = BT::Blackboard::create();
    result->set("job_id", job_id_);
    result->set("scan_id", scan_id_);
    result->set("wash_plan_id", context_->wash_plan_id);
    for (const auto& pair : endpoints_) result->set(pair.first, pair.second);
    return result;
  }
  void clearContext()
  {
    context_->paused = false;
    context_->failed = false;
    context_->cleanup = false;
    context_->message.clear();
  }
  void tick()
  {
    try
    {
      if (state_ == "running" || state_ == "pausing" || state_ == "resetting")
      {
        if (state_ == "resetting" && !context_->cleanup && context_->active.empty())
        {
          if (tree_.rootNode()) tree_.haltTree();
          clearContext();
          context_->cleanup = true;
          tree_ = factory_.createTree("Reset", blackboard());
          message_ = "Canceling path production, removing its divider, and cleaning up the planning scene";
        }
        const auto status = tree_.rootNode() ? tree_.tickExactlyOnce() : BT::NodeStatus::IDLE;
        if (context_->failed && !context_->cleanup && state_ != "resetting")
        {
          state_ = "pausing";
          message_ = context_->message;
        }
        if (context_->uncertain_service && !context_->cleanup)
        {
          state_ = context_->active.empty() ? "failed" : "pausing";
          message_ = context_->message;
        }
        if (state_ == "pausing" && context_->active.empty())
        {
          state_ = context_->failed ? "failed" : "paused";
          message_ = context_->failed ? context_->message : "Stopped; ready to resume";
        }
        if (BT::isStatusCompleted(status))
        {
          if (context_->cleanup)
          {
            state_ = status == BT::NodeStatus::SUCCESS ? "idle" : "failed";
            message_ = state_ == "idle" ? "Reset complete" : context_->message;
            context_->cleanup = false;
            context_->paused = true;
          }
          else if (status == BT::NodeStatus::SUCCESS)
          { state_ = "completed"; message_ = "Scan complete: OctoMap applied, mesh reconstructed, and wash paths ready"; }
          else { state_ = "failed"; message_ = context_->message; }
        }
      }
    }
    catch (const std::exception& error)
    {
      context_->fail(error.what());
      state_ = context_->active.empty() ? "failed" : "pausing";
      message_ = error.what();
    }
    publish();
  }
  void publish()
  {
    Status status;
    status.state = state_;
    status.message = message_;
    status.job_id = job_id_;
    status.scan_id = scan_id_;
    status.wash_plan_id = context_->wash_plan_id;
    status.active_nodes.assign(context_->active.begin(), context_->active.end());
    status.can_start = state_ == "idle";
    status.can_resume = state_ == "paused";
    status.can_reset = state_ != "resetting" && !context_->uncertain_service;
    publisher_->publish(status);
  }
  std::shared_ptr<RunContext> context_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  std::string tree_file_, state_ = "idle", message_ = "Ready", job_id_, scan_id_;
  double service_timeout_, goal_timeout_, tick_period_;
  std::map<std::string, std::string> endpoints_;
  rclcpp::Publisher<Status>::SharedPtr publisher_;
  rclcpp::Service<StartScan>::SharedPtr start_;
  rclcpp::Service<Trigger>::SharedPtr stop_, resume_, reset_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace preentend_orchestrator

namespace
{
volatile std::sig_atomic_t stop_requested = 0;
void requestStop(int) { stop_requested = 1; }
}

int main(int argc, char** argv)
{
  // Keep ROS available while canceling our owned action on SIGINT/SIGTERM.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  try
  {
    auto node = std::make_shared<preentend_orchestrator::Orchestrator>();
    node->initialize();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !stop_requested)
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    node->stopForShutdown();
    rclcpp::shutdown();
    return 0;
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(rclcpp::get_logger("preentend_orchestrator"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}

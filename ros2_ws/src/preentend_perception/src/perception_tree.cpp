#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "preentend_perception/action/run_perception.hpp"
#include "preentend_perception/srv/discard_session.hpp"
#include "bt_nodes.hpp"

using Run = preentend_perception::action::RunPerception;
using RunHandle = rclcpp_action::ServerGoalHandle<Run>;
using Discard = preentend_perception::srv::DiscardSession;

class PerceptionTree : public rclcpp::Node {
public:
  PerceptionTree() : Node("perception_tree") {
    tree_file_ = declare_parameter<std::string>("tree_file",
      ament_index_cpp::get_package_share_directory("preentend_perception") + "/behavior_trees/scan_and_reconstruct.xml");
    viewpoints_ = declare_parameter<std::vector<std::string>>("viewpoints", {"pose_1", "pose_2"});
    action_timeout_ = declare_parameter<double>("action_timeout", 180.0);
    service_timeout_ = declare_parameter<double>("service_timeout", 120.0);
    if (viewpoints_.empty() || action_timeout_ <= 0 || service_timeout_ <= 0) {
      throw std::invalid_argument("Viewpoints and positive timeouts are required");
    }
  }
  void start() {
    auto self = shared_from_this();
    discard_ = create_client<Discard>("perception/discard_session");
    server_ = rclcpp_action::create_server<Run>(self, "perception/run",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Run::Goal>) {
        bool expected = false;
        return busy_.compare_exchange_strong(expected, true) ?
          rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<RunHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const std::shared_ptr<RunHandle> handle) {
        auto self = std::static_pointer_cast<PerceptionTree>(shared_from_this());
        std::thread([self, handle]() {self->execute(handle);}).detach();
      });
    RCLCPP_INFO(get_logger(), "Behavior tree action ready: /perception/run (%s)", tree_file_.c_str());
  }
private:
  void execute(const std::shared_ptr<RunHandle> handle) {
    auto result = std::make_shared<Run::Result>();
    auto blackboard = BT::Blackboard::create();
    blackboard->set("viewpoints", handle->get_goal()->viewpoints.empty() ? viewpoints_ : handle->get_goal()->viewpoints);
    blackboard->set("accumulate", handle->get_goal()->accumulate);
    blackboard->set("save", handle->get_goal()->save_surface);
    blackboard->set("session", std::string());
    blackboard->set("error", std::string());
    blackboard->set("path", std::string());
    try {
      auto requested = handle->get_goal()->viewpoints;
      if (!requested.empty()) {
        auto configured = viewpoints_;
        std::sort(requested.begin(), requested.end());
        std::sort(configured.begin(), configured.end());
        if (requested != configured) {throw std::runtime_error("Goal viewpoints must contain each configured viewpoint exactly once");}
      }
      BT::BehaviorTreeFactory factory;
      auto node = shared_from_this();
      factory.registerNodeType<ForEachViewpoint>("ForEachViewpoint");
      factory.registerNodeType<StartSessionLeaf>("StartSession", node, "perception/start_session", service_timeout_);
      factory.registerNodeType<ViewpointAction<preentend_perception::action::MoveViewpoint>>("MoveViewpoint", node, "perception/move_viewpoint", action_timeout_);
      factory.registerNodeType<ViewpointAction<preentend_perception::action::CaptureViewpoint>>("CaptureViewpoint", node, "perception/capture_viewpoint", action_timeout_);
      factory.registerNodeType<FinalizeScanLeaf>("FinalizeScan", node, "perception/finalize_scan", service_timeout_);
      factory.registerNodeType<ReconstructSurfaceLeaf>("ReconstructSurface", node, "perception/reconstruct_surface", service_timeout_);
      factory.registerNodeType<PublishSurfaceLeaf>("PublishSurface", node, "perception/publish_surface", service_timeout_);
      auto tree = factory.createTreeFromFile(tree_file_, blackboard);
      BT::StdCoutLogger logger(tree);
      BT::NodeStatus status = BT::NodeStatus::RUNNING;
      while (rclcpp::ok() && !handle->is_canceling() && status == BT::NodeStatus::RUNNING) {
        status = tree.tickOnce();
        auto feedback = std::make_shared<Run::Feedback>();
        std::string viewpoint;
        (void)blackboard->get("viewpoint", viewpoint);
        feedback->status = viewpoint.empty() ? "Running perception tree" : "Processing " + viewpoint;
        handle->publish_feedback(feedback);
        std::this_thread::sleep_for(50ms);
      }
      if (status != BT::NodeStatus::SUCCESS || handle->is_canceling()) {tree.haltTree();}
      (void)blackboard->get("fused", result->fused_cloud);
      (void)blackboard->get("surface", result->surface_cloud);
      (void)blackboard->get("path", result->saved_path);
      if (handle->is_canceling()) {
        result->message = "Perception canceled";
      } else if (status == BT::NodeStatus::SUCCESS) {
        result->success = true;
        result->message = "Perception completed";
      } else {
        (void)blackboard->get("error", result->message);
        if (result->message.empty()) {result->message = "Perception tree failed";}
      }
    } catch (const std::exception & e) {result->message = e.what();}
    if (!result->success) {
      std::string session;
      (void)blackboard->get("session", session);
      if (!session.empty() && discard_->wait_for_service(1s)) {
        auto request = std::make_shared<Discard::Request>();
        request->session_id = session;
        auto future = discard_->async_send_request(request);
        // An action cancellation can still be settling in the backend. Retry discard.
        for (int i = 0; i < 50 && rclcpp::ok(); ++i) {
          if (future.wait_for(100ms) != std::future_status::ready) {continue;}
          auto response = future.get();
          if (response->success || response->message != "Perception is busy") {break;}
          std::this_thread::sleep_for(100ms);
          future = discard_->async_send_request(request);
        }
      }
    }
    busy_.store(false);
    if (!rclcpp::ok()) {return;}
    if (handle->is_canceling()) {handle->canceled(result);}
    else if (result->success) {handle->succeed(result);}
    else {handle->abort(result);}
  }
  std::atomic_bool busy_{false};
  std::string tree_file_;
  std::vector<std::string> viewpoints_;
  double action_timeout_, service_timeout_;
  rclcpp_action::Server<Run>::SharedPtr server_;
  rclcpp::Client<Discard>::SharedPtr discard_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PerceptionTree>();
  node->start();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}

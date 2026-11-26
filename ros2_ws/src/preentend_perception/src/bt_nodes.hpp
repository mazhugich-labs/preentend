#pragma once
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/control_node.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "preentend_perception/action/move_viewpoint.hpp"
#include "preentend_perception/action/capture_viewpoint.hpp"
#include "preentend_perception/srv/start_session.hpp"
#include "preentend_perception/srv/discard_session.hpp"
#include "preentend_perception/srv/finalize_scan.hpp"
#include "preentend_perception/srv/reconstruct_surface.hpp"
#include "preentend_perception/srv/publish_surface.hpp"

using Cloud = sensor_msgs::msg::PointCloud2;
using namespace std::chrono_literals;

class ForEachViewpoint : public BT::ControlNode {
public:
  ForEachViewpoint(const std::string & name, const BT::NodeConfig & config)
  : BT::ControlNode(name, config) {}
  static BT::PortsList providedPorts() { return {
    BT::InputPort<std::vector<std::string>>("viewpoints"), BT::OutputPort<std::string>("viewpoint")}; }
  BT::NodeStatus tick() override {
    if (childrenCount() != 1) {throw BT::RuntimeError("ForEachViewpoint requires one child");}
    auto names = getInput<std::vector<std::string>>("viewpoints");
    if (!names || names->empty()) {throw BT::RuntimeError("No viewpoints configured");}
    if (index_ >= names->size()) { index_ = 0; return BT::NodeStatus::SUCCESS; }
    setOutput("viewpoint", names.value()[index_]);
    auto status = children_nodes_[0]->executeTick();
    if (status == BT::NodeStatus::RUNNING) {return status;}
    resetChildren();
    if (status != BT::NodeStatus::SUCCESS) {index_ = 0; return BT::NodeStatus::FAILURE;}
    ++index_;
    if (index_ == names->size()) {index_ = 0; return BT::NodeStatus::SUCCESS;}
    return BT::NodeStatus::RUNNING;
  }
  void halt() override {index_ = 0; BT::ControlNode::halt();}
private:
  size_t index_ = 0;
};

template<class Action>
class ViewpointAction : public BT::StatefulActionNode {
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;
  struct CancelState {
    std::mutex mutex;
    bool canceled = false;
    typename GoalHandle::SharedPtr handle;
  };
public:
  ViewpointAction(const std::string & name, const BT::NodeConfig & config,
    rclcpp::Node::SharedPtr node, const std::string & topic, double timeout)
  : BT::StatefulActionNode(name, config), node_(node), timeout_(timeout) {
    client_ = rclcpp_action::create_client<Action>(node_, topic);
  }
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("session"),
    BT::InputPort<std::string>("viewpoint"), BT::OutputPort<std::string>("error")};}
  BT::NodeStatus onStart() override {
    cancel_state_ = std::make_shared<CancelState>();
    handle_.reset(); result_future_ = {};
    typename Action::Goal goal;
    goal.session_id = getInput<std::string>("session").value();
    goal.viewpoint = getInput<std::string>("viewpoint").value();
    goal_ = goal;
    sent_ = false;
    deadline_ = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout_));
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {
    if (std::chrono::steady_clock::now() >= deadline_) {onHalted(); return fail("Action timed out: " + name());}
    if (!sent_) {
      if (!client_->action_server_is_ready()) {return BT::NodeStatus::RUNNING;}
    typename rclcpp_action::Client<Action>::SendGoalOptions options;
    auto state = cancel_state_; auto client = client_;
    options.goal_response_callback = [state, client](typename GoalHandle::SharedPtr handle) {
      std::lock_guard<std::mutex> lock(state->mutex);
      state->handle = handle;
      if (handle && state->canceled) {client->async_cancel_goal(handle);}
    };
    goal_future_ = client_->async_send_goal(goal_, options);
      sent_ = true;
    }
    if (!handle_) {
      if (goal_future_.wait_for(0s) != std::future_status::ready) {return BT::NodeStatus::RUNNING;}
      handle_ = goal_future_.get();
      if (!handle_) {return fail("Action rejected: " + name());}
      result_future_ = client_->async_get_result(handle_);
    }
    if (result_future_.wait_for(0s) != std::future_status::ready) {return BT::NodeStatus::RUNNING;}
    auto wrapped = result_future_.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result || !wrapped.result->success) {
      return fail(wrapped.result ? wrapped.result->message : "Action failed: " + name());
    }
    return BT::NodeStatus::SUCCESS;
  }
  void onHalted() override {
    if (cancel_state_) {
      std::lock_guard<std::mutex> lock(cancel_state_->mutex);
      cancel_state_->canceled = true;
      if (cancel_state_->handle) {client_->async_cancel_goal(cancel_state_->handle);}
    }
  }
private:
  BT::NodeStatus fail(const std::string & text) {setOutput("error", text); return BT::NodeStatus::FAILURE;}
  rclcpp::Node::SharedPtr node_;
  typename rclcpp_action::Client<Action>::SharedPtr client_;
  typename GoalHandle::SharedPtr handle_;
  std::shared_future<typename GoalHandle::SharedPtr> goal_future_;
  std::shared_future<typename GoalHandle::WrappedResult> result_future_;
  std::shared_ptr<CancelState> cancel_state_;
  std::chrono::steady_clock::time_point deadline_;
  double timeout_;
  typename Action::Goal goal_;
  bool sent_ = false;
};

template<class Service>
class RosServiceLeaf : public BT::StatefulActionNode {
public:
  RosServiceLeaf(const std::string & name, const BT::NodeConfig & config,
    rclcpp::Node::SharedPtr node, const std::string & topic, double timeout)
  : BT::StatefulActionNode(name, config), timeout_(timeout) {
    client_ = node->create_client<Service>(topic);
  }
  BT::NodeStatus onStart() override {
    request_ = std::make_shared<typename Service::Request>();
    populate(*request_);
    sent_ = false;
    deadline_ = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout_));
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {
    if (!sent_) {
      if (client_->service_is_ready()) {future_ = client_->async_send_request(request_).future.share(); sent_ = true;}
      else if (std::chrono::steady_clock::now() >= deadline_) {return fail("Service unavailable: " + name());}
      else {return BT::NodeStatus::RUNNING;}
    }
    if (future_.wait_for(0s) == std::future_status::ready) {
      auto response = future_.get();
      if (!response->success) {return fail(response->message);}
      consume(*response);
      return BT::NodeStatus::SUCCESS;
    }
    if (std::chrono::steady_clock::now() >= deadline_) {return fail("Service timed out: " + name());}
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}
protected:
  virtual void populate(typename Service::Request &) = 0;
  virtual void consume(const typename Service::Response &) = 0;
  BT::NodeStatus fail(const std::string & text) {this->setOutput("error", text); return BT::NodeStatus::FAILURE;}
private:
  typename rclcpp::Client<Service>::SharedPtr client_;
  typename rclcpp::Client<Service>::SharedFuture future_;
  typename Service::Request::SharedPtr request_;
  bool sent_ = false;
  std::chrono::steady_clock::time_point deadline_;
  double timeout_;
};

class StartSessionLeaf : public BT::StatefulActionNode {
  using S = preentend_perception::srv::StartSession;
  using D = preentend_perception::srv::DiscardSession;
  struct State {
    std::mutex mutex;
    bool canceled = false;
    bool cleanup_sent = false;
    std::string session;
    rclcpp::Client<D>::SharedPtr discard;
    // Keep the client alive until an in-flight response is received.
    rclcpp::Client<S>::SharedPtr start;
    void cleanup() {
      if (canceled && !cleanup_sent && !session.empty()) {
        cleanup_sent = true;
        auto request = std::make_shared<D::Request>();
        request->session_id = session;
        discard->async_send_request(request);
      }
    }
  };
public:
  StartSessionLeaf(const std::string & name, const BT::NodeConfig & config,
    rclcpp::Node::SharedPtr node, const std::string & topic, double timeout)
  : BT::StatefulActionNode(name, config), node_(node), topic_(topic), timeout_(timeout) {}
  static BT::PortsList providedPorts() {return {BT::OutputPort<std::string>("session"), BT::OutputPort<std::string>("error")};}
  BT::NodeStatus onStart() override {
    state_ = std::make_shared<State>();
    state_->start = node_->create_client<S>(topic_);
    state_->discard = node_->create_client<D>("perception/discard_session");
    deadline_ = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout_));
    sent_ = false;
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {
    if (!sent_ && state_->start->service_is_ready()) {
      auto state = state_;
      future_ = state_->start->async_send_request(std::make_shared<S::Request>(),
        [state](rclcpp::Client<S>::SharedFuture future) {
          std::lock_guard<std::mutex> lock(state->mutex);
          auto response = future.get();
          if (response->success) {state->session = response->session_id;}
          state->cleanup();
          state->start.reset();
        }).future;
      sent_ = true;
    }
    if (sent_ && future_.wait_for(0s) == std::future_status::ready) {
      auto response = future_.get();
      if (!response->success) {setOutput("error", response->message); return BT::NodeStatus::FAILURE;}
      setOutput("session", response->session_id);
      return BT::NodeStatus::SUCCESS;
    }
    if (std::chrono::steady_clock::now() >= deadline_) {
      onHalted(); setOutput("error", "Start session service timed out"); return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {
    if (!state_) {return;}
    std::lock_guard<std::mutex> lock(state_->mutex);
    state_->canceled = true;
    state_->cleanup();
  }
private:
  rclcpp::Node::SharedPtr node_;
  std::string topic_;
  double timeout_;
  bool sent_ = false;
  std::shared_ptr<State> state_;
  rclcpp::Client<S>::SharedFuture future_;
  std::chrono::steady_clock::time_point deadline_;
};
class FinalizeScanLeaf : public RosServiceLeaf<preentend_perception::srv::FinalizeScan> {
  using S = preentend_perception::srv::FinalizeScan;
public:
  using RosServiceLeaf<S>::RosServiceLeaf;
  static BT::PortsList providedPorts() {return {BT::InputPort<std::string>("session"), BT::InputPort<bool>("accumulate"), BT::OutputPort<Cloud>("cloud"), BT::OutputPort<std::string>("error")};}
  void populate(S::Request & request) override {request.session_id = getInput<std::string>("session").value(); request.accumulate = getInput<bool>("accumulate").value();}
  void consume(const S::Response & response) override {setOutput("cloud", response.cloud);}
};
class ReconstructSurfaceLeaf : public RosServiceLeaf<preentend_perception::srv::ReconstructSurface> {
  using S = preentend_perception::srv::ReconstructSurface;
public:
  using RosServiceLeaf<S>::RosServiceLeaf;
  static BT::PortsList providedPorts() {return {BT::InputPort<Cloud>("input"), BT::OutputPort<Cloud>("output"), BT::OutputPort<std::string>("error")};}
  void populate(S::Request & request) override {request.cloud = getInput<Cloud>("input").value();}
  void consume(const S::Response & response) override {setOutput("output", response.cloud);}
};
class PublishSurfaceLeaf : public RosServiceLeaf<preentend_perception::srv::PublishSurface> {
  using S = preentend_perception::srv::PublishSurface;
public:
  using RosServiceLeaf<S>::RosServiceLeaf;
  static BT::PortsList providedPorts() {return {BT::InputPort<Cloud>("cloud"), BT::InputPort<bool>("save"), BT::OutputPort<std::string>("path"), BT::OutputPort<std::string>("error")};}
  void populate(S::Request & request) override {request.cloud = getInput<Cloud>("cloud").value(); request.save = getInput<bool>("save").value();}
  void consume(const S::Response & response) override {setOutput("path", response.path);}
};

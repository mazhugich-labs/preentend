#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <thread>
#include <unordered_set>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <preentend_wash/action/build_wash_trajectory.hpp>
#include <preentend_wash/ik_search.hpp>
#include <preentend_wash/cartesian_timing.hpp>
#include <preentend_wash/srv/retime_trajectory.hpp>

using namespace std::chrono_literals;
using Action = preentend_wash::action::BuildWashTrajectory;
using Handle = rclcpp_action::ServerGoalHandle<Action>;

class Builder
{
public:
  explicit Builder(const rclcpp::Node::SharedPtr & node): node_(node), loader_(node, "robot_description")
  {
    model_ = loader_.getModel();
    if (!model_) throw std::runtime_error("Could not load wash robot model");
    combined_name_ = parameter<std::string>("combined_group", "preentend");
    combined_ = model_->getJointModelGroup(combined_name_);
    if (!combined_) throw std::runtime_error("Unknown combined wash group");
    for (size_t i=0; i<2; ++i) {
      const auto prefix="robot_"+std::to_string(i+1);
      groups_[i] = model_->getJointModelGroup(parameter<std::string>(prefix+"_group", prefix));
      tips_[i] = parameter<std::string>(prefix+"_tip", prefix+"_eef_tcp");
      tracks_[i] = parameter<std::string>(prefix+"_track", prefix+"_ea_track_link_joint");
      if (!groups_[i] || groups_[i]->getActiveJointModels().empty() || !model_->hasLinkModel(tips_[i]) || !model_->hasJointModel(tracks_[i]))
        throw std::runtime_error("Invalid robot wash group, tip or track");
    }
    std::unordered_set<std::string> used;
    const std::unordered_set<std::string> combined_variables(combined_->getVariableNames().begin(),combined_->getVariableNames().end());
    for (const auto group:groups_)
      for (const auto & name:group->getVariableNames())
        if (!combined_variables.count(name) || !used.insert(name).second)
          throw std::runtime_error("Wash robot groups must be disjoint subgroups of the combined group");
    if (used.size()!=combined_variables.size()) throw std::runtime_error("Wash robot groups must cover the combined group");
    ik_timeout_=positive("ik_timeout", .05); timeout_=positive("planning_timeout",300.);
    velocity_=positive("velocity_scaling",1.); acceleration_=positive("acceleration_scaling",1.);
    if (velocity_>1. || acceleration_>1.) throw std::runtime_error("Scaling factors must be <=1");
    max_rot_=positive("max_revolute_jump",.3); max_lin_=positive("max_prismatic_jump",.1);
    rot_step_=positive("collision_revolute_step",.02); lin_step_=positive("collision_prismatic_step",.01);
    position_tolerance_=positive("position_tolerance",.002); orientation_tolerance_=positive("orientation_tolerance",.02);
    linear_speed_=positive("cartesian_speed",.2); angular_speed_=positive("angular_speed",1.);
    attempts_=parameter<int>("first_ik_attempts",96); path_attempts_=parameter<int>("path_planning_attempts",3);
    max_points_=parameter<int>("max_waypoints",20000);
    if (attempts_<1 || attempts_>100 || path_attempts_<1 || path_attempts_>20 || max_points_<2 || max_points_>100000)
      throw std::runtime_error("Invalid wash IK/sample limits");
    track_seed_=parameter<bool>("track_seed_follow_tcp",true);
    search_.width=parameter<int>("ik_search_width",6);
    search_.initial_samples=attempts_;
    search_.recovery_timeout=positive("recovery_ik_timeout",.02);
    search_.local_timeout=positive("local_ik_timeout",.003);
    search_.diversity_weight=positive("ik_diversity_weight",.2);
    search_.joint_margin_weight=positive("joint_margin_weight",.01);
    search_.self_clearance=positive("preferred_self_clearance",.2);
    search_.self_clearance_weight=positive("self_clearance_weight",.5);
    search_.normal_track_weight=positive("normal_track_weight",.5);
    search_.reach_weight=positive("wrist_distance_weight",.1);
    search_.axial_step=positive("axial_rotation_step",.05);
    search_.axial_limit=positive("max_axial_rotation",6.283185307179586);
    search_.axial_free=parameter<bool>("allow_axial_rotation",true);
    search_.preferred_reach=positive("preferred_wrist_distance",1.4);
    if (search_.width<1 || search_.width>16) throw std::runtime_error("ik_search_width must be in [1,16]");
    const auto mount=parameter<std::vector<double>>("tcp_rotation_rpy",{0.,-1.5707963267948966,0.});
    if (mount.size()!=3 || !std::all_of(mount.begin(),mount.end(),[](double x){return std::isfinite(x);}))
      throw std::runtime_error("tcp_rotation_rpy must contain three finite angles");
    const Eigen::Matrix3d correction=(Eigen::AngleAxisd(mount[2],Eigen::Vector3d::UnitZ())*
      Eigen::AngleAxisd(mount[1],Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(mount[0],Eigen::Vector3d::UnitX())).toRotationMatrix();
    search_.axial_axis=correction.transpose()*Eigen::Vector3d::UnitZ();
    search_.initial_timeout=ik_timeout_; search_.revolute_jump=max_rot_; search_.prismatic_jump=max_lin_;
    search_.position_tolerance=position_tolerance_; search_.orientation_tolerance=orientation_tolerance_;
    search_.track_follow=track_seed_;
    search_.linear_step=lin_step_; search_.rotation_step=rot_step_;
    require_map_=parameter<bool>("require_vehicle_octomap",true);
    scene_client_=node_->create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene");
    retime_group_=node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    retime_service_=node_->create_service<preentend_wash::srv::RetimeTrajectory>("retime_wash_trajectory",
      [this](const preentend_wash::srv::RetimeTrajectory::Request::SharedPtr request,
             preentend_wash::srv::RetimeTrajectory::Response::SharedPtr response) {
        try {
          const auto deadline=std::chrono::steady_clock::now()+std::chrono::duration<double>(timeout_);
          auto guard=[&]{if(!rclcpp::ok() || std::chrono::steady_clock::now()>deadline)
              throw std::runtime_error("Trajectory retiming stopped or timed out");};
          const auto scene=snapshot(guard);
          const auto timed=preentend_wash::retimeCartesian(*scene,combined_,groups_,tips_,request->trajectory,
              {request->cartesian_speed,request->angular_speed,request->velocity_scaling,request->acceleration_scaling},guard);
          response->trajectory=timed.trajectory; response->duration=timed.duration;
          response->max_cartesian_speed=timed.max_linear; response->max_angular_speed=timed.max_angular;
          response->success=true; response->message="Local Cartesian timing complete";
        } catch(const std::exception & error) {response->success=false; response->message=error.what();}
      },rclcpp::ServicesQoS(),retime_group_);
    server_=rclcpp_action::create_server<Action>(node_,"build_wash_trajectory",
      [this](const auto &, const std::shared_ptr<const Action::Goal> request) {
        const auto n=request->robot_1_path.poses.size();
        if (n<2 || n>static_cast<size_t>(max_points_) || request->robot_2_path.poses.size()!=n ||
            request->robot_1_path.header.frame_id.empty() ||
            request->robot_1_path.header.frame_id!=request->robot_2_path.header.frame_id)
          return rclcpp_action::GoalResponse::REJECT;
        bool expected=false;
        if (!busy_.compare_exchange_strong(expected,true)) return rclcpp_action::GoalResponse::REJECT;
        stop_=false;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const auto &) {stop_=true; return rclcpp_action::CancelResponse::ACCEPT;},
      [this](const auto handle) {
        if (thread_.joinable()) thread_.join();
        thread_=std::thread([this,handle] {run(handle);});
      });
  }
  ~Builder() {stop_=true; if (thread_.joinable()) thread_.join();}

private:
  template<class T> T parameter(const std::string & name, const T & value) {
    if (!node_->has_parameter(name)) return node_->declare_parameter<T>(name,value);
    return node_->get_parameter(name).get_value<T>();
  }
  double positive(const std::string & name,double fallback) {
    double value=parameter<double>(name,fallback);
    if (!std::isfinite(value) || value<=0.) throw std::runtime_error(name+" must be finite and positive");
    return value;
  }
  void check() {
    if (stop_ || !rclcpp::ok()) throw std::runtime_error("Wash joint planning canceled");
    if (std::chrono::steady_clock::now()-started_>std::chrono::duration<double>(timeout_))
      throw std::runtime_error("Wash joint planning timed out");
  }
  Eigen::Isometry3d pose(const geometry_msgs::msg::Pose & p) {
    Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
    Eigen::Vector3d t(p.position.x,p.position.y,p.position.z);
    if (!t.allFinite() || !q.coeffs().allFinite() || std::abs(q.norm()-1.)>1e-4)
      throw std::runtime_error("Invalid wash Cartesian pose");
    Eigen::Isometry3d result=Eigen::Isometry3d::Identity(); result.linear()=q.normalized().toRotationMatrix(); result.translation()=t;
    return result;
  }
  void feedback(const std::shared_ptr<Handle> & handle,const std::string & stage,size_t n,size_t total) {
    auto message=std::make_shared<Action::Feedback>(); message->stage=stage;
    message->completed_waypoints=n; message->total_waypoints=total; handle->publish_feedback(message);
  }
  std::string collisionMessage(const planning_scene::PlanningScene & scene,const moveit::core::RobotState & state,const std::string & group) {
    collision_detection::CollisionRequest request; collision_detection::CollisionResult result;
    request.group_name=group; request.contacts=true; request.max_contacts=1; request.max_contacts_per_pair=1;
    scene.checkCollision(request,result,state);
    if (!result.contacts.empty()) {
      const auto pair=result.contacts.begin()->first;
      return "Collision: "+pair.first+" / "+pair.second;
    }
    return "Combined state is in collision";
  }
  void validateEdge(const planning_scene::PlanningScene & scene,const moveit::core::RobotState & from,
                    const moveit::core::RobotState & to,bool jumps) {
    size_t subdivisions=1;
    for (const auto joint:combined_->getActiveJointModels()) {
      const bool linear=joint->getType()==moveit::core::JointModel::PRISMATIC;
      const double distance=joint->distance(from.getJointPositions(joint),to.getJointPositions(joint));
      if (jumps && distance>(linear?max_lin_:max_rot_)) throw std::runtime_error("Wash IK joint jump at "+joint->getName());
      subdivisions=std::max(subdivisions,static_cast<size_t>(std::ceil(distance/(linear?lin_step_:rot_step_))));
    }
    if (subdivisions>10000) throw std::runtime_error("Wash edge exceeds collision sampling limit");
    moveit::core::RobotState sample(from);
    for (size_t i=1;i<=subdivisions;++i) {
      check(); from.interpolate(to,static_cast<double>(i)/subdivisions,sample); sample.update();
      if (!sample.satisfiesBounds(combined_,1e-6) || scene.isStateColliding(sample,combined_name_))
        throw std::runtime_error("Combined wash trajectory is in collision or outside joint bounds");
    }
  }
  planning_scene::PlanningScenePtr snapshot(const std::function<void()> & guard) {
    while(!scene_client_->wait_for_service(100ms)) guard();
    auto request=std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>(); request->components.components=1023;
    auto future=scene_client_->async_send_request(request);
    try {while(future.wait_for(50ms)!=std::future_status::ready) guard();}
    catch(...) {scene_client_->remove_pending_request(future); throw;}
    const auto message=future.get()->scene;
    if(require_map_ && message.world.octomap.octomap.data.empty())
      throw std::runtime_error("Vehicle collision octomap is absent; run Perception before Wash");
    std::unordered_set<std::string> present(message.robot_state.joint_state.name.begin(),message.robot_state.joint_state.name.end());
    for(const auto & name:combined_->getVariableNames())
      if(!present.count(name)) throw std::runtime_error("MoveIt current joint state is incomplete: "+name);
    auto scene=std::make_shared<planning_scene::PlanningScene>(model_);
    if(!scene->setPlanningSceneMsg(message)) throw std::runtime_error("Could not load MoveIt planning scene");
    return scene;
  }
  void run(const std::shared_ptr<Handle> & handle) {
    auto output=std::make_shared<Action::Result>(); started_=std::chrono::steady_clock::now();
    try {
      const auto scene_snapshot=snapshot([this]{check();});
      auto & scene=*scene_snapshot;
      const auto goal=handle->get_goal();
      auto search=search_;
      if (goal->lock_orientation) search.axial_free=false;
      const auto frame=goal->robot_1_path.header.frame_id;
      if (!scene.knowsFrameTransform(frame)) throw std::runtime_error("Unknown wash frame: "+frame);
      const Eigen::Isometry3d frame_transform=scene.getFrameTransform(frame);
      moveit::core::RobotState state(scene.getCurrentState());
      robot_trajectory::RobotTrajectory trajectory(model_,combined_name_);
      const size_t count=goal->robot_1_path.poses.size();
      std::vector<preentend_wash::Targets> targets;
      targets.reserve(count);
      for(size_t i=0;i<count;++i) {
        check();
        for(const auto * stamped:{&goal->robot_1_path.poses[i],&goal->robot_2_path.poses[i]})
          if (!stamped->header.frame_id.empty() && stamped->header.frame_id!=frame)
            throw std::runtime_error("Wash pose frame differs from path frame");
        targets.push_back({frame_transform*pose(goal->robot_1_path.poses[i].pose),
                           frame_transform*pose(goal->robot_2_path.poses[i].pose)});
      }
      bool complete=false;
      std::string last_failure;
      size_t furthest=0;
      for (int path_attempt=0;path_attempt<path_attempts_;++path_attempt) {
        state=scene.getCurrentState(); trajectory.clear();
        try {
          // Generate independent arm candidates without pruning them against
          // the other arm's old posture. Every complete paired path is checked
          // against the original scene/ACM before it can leave the builder.
          moveit_msgs::msg::PlanningScene scene_message; scene.getPlanningSceneMsg(scene_message);
          auto independent=std::make_shared<planning_scene::PlanningScene>(model_);
          independent->setPlanningSceneMsg(scene_message);
          auto & candidate_acm=independent->getAllowedCollisionMatrixNonConst();
          for(const auto a:groups_[0]->getUpdatedLinkModels())
            for(const auto b:groups_[1]->getUpdatedLinkModels()) candidate_acm.setEntry(a->getName(),b->getName(),true);
          preentend_wash::IKSearch planner(*independent,combined_,groups_,tips_,tracks_,search,[this]{check();},
            [this,&scene](const auto & a,const auto & b){validateEdge(scene,a,b,true);},
            [this,&scene](const auto & candidate,const auto & group){return collisionMessage(scene,candidate,group);},
            [this,&handle,count](size_t reached,const std::string & text){
              auto fb=std::make_shared<Action::Feedback>(); fb->stage="inverse_kinematics";
              fb->completed_waypoints=reached; fb->total_waypoints=count; fb->message=text; handle->publish_feedback(fb);
            });
          const auto route=planner.run(targets);
          for(size_t i=0;i<route.positions.size();++i) {
            check(); state.setJointGroupPositions(combined_,route.positions[i]); state.update();
            if (!i) moveit::core::robotStateToRobotStateMsg(state,output->first_state);
            trajectory.addSuffixWayPoint(state,0.);
          }
          output->robot_1_axial_rotations=route.axial[0]; output->robot_2_axial_rotations=route.axial[1];
          output->ik_candidates+=route.evaluated;
          complete=true; break;
        } catch(const preentend_wash::SearchFailure & error) {
          check(); output->ik_candidates+=error.evaluated;
          if(error.waypoint>=furthest) {furthest=error.waypoint; last_failure=error.what();}
          auto message=std::make_shared<Action::Feedback>(); message->stage="replanning";
          message->total_waypoints=count; message->message="Attempt "+std::to_string(path_attempt+1)+": "+error.what();
          handle->publish_feedback(message);
        }
      }
      if (!complete) throw std::runtime_error("Wash route failed after "+std::to_string(path_attempts_)+" posture attempts: "+last_failure);
      check(); feedback(handle,"time_parameterization",count,count);
      trajectory.unwind();
      trajectory_processing::TimeOptimalTrajectoryGeneration timing(1e-4,.02,1e-5);
      if (!timing.computeTimeStamps(trajectory,velocity_,acceleration_)) throw std::runtime_error("Wash time parameterization failed");
      if (trajectory.getWayPointCount()>200000) throw std::runtime_error("Timed wash trajectory exceeds waypoint limit");
      moveit_msgs::msg::RobotTrajectory geometric; trajectory.getRobotTrajectoryMsg(geometric);
      output->trajectory=preentend_wash::retimeCartesian(scene,combined_,groups_,tips_,geometric,
          {linear_speed_,angular_speed_,velocity_,acceleration_},[this]{check();}).trajectory;
      check(); output->success=true; output->message="Complete coordinated wash trajectory planned";
      handle->succeed(output);
    } catch (const std::exception & error) {
      output->success=false; output->message=error.what();
      output->trajectory=moveit_msgs::msg::RobotTrajectory();
      output->robot_1_axial_rotations.clear(); output->robot_2_axial_rotations.clear();
      if (rclcpp::ok()) {if (handle->is_canceling()) handle->canceled(output); else handle->abort(output);}
    }
    busy_=false;
  }
  rclcpp::Node::SharedPtr node_; robot_model_loader::RobotModelLoader loader_; moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup * combined_; std::array<const moveit::core::JointModelGroup *,2> groups_;
  std::string combined_name_; std::array<std::string,2> tips_,tracks_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  rclcpp::CallbackGroup::SharedPtr retime_group_;
  rclcpp::Service<preentend_wash::srv::RetimeTrajectory>::SharedPtr retime_service_;
  std::thread thread_; std::atomic<bool> busy_{false},stop_{false};
  std::chrono::steady_clock::time_point started_;
  double ik_timeout_,timeout_,velocity_,acceleration_,max_rot_,max_lin_,rot_step_,lin_step_;
  double position_tolerance_,orientation_tolerance_,linear_speed_,angular_speed_;
  int attempts_,path_attempts_,max_points_; bool track_seed_,require_map_;
  preentend_wash::SearchOptions search_;
};

int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("action_build_wash_trajectory",rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  try {
    Builder builder(node); rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node); executor.spin();
  } catch (const std::exception & error) {RCLCPP_FATAL(node->get_logger(),"%s",error.what()); rclcpp::shutdown(); return 1;}
  rclcpp::shutdown(); return 0;
}

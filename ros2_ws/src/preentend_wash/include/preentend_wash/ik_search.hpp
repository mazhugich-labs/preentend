#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <exception>
#include <future>
#include <cmath>
#include <functional>
#include <limits>
#include <string>
#include <unordered_set>
#include <stdexcept>
#include <vector>
#include <moveit/planning_scene/planning_scene.hpp>

namespace preentend_wash
{
using Targets = std::array<Eigen::Isometry3d, 2>;

struct SearchOptions
{
  size_t width=6, initial_samples=96;
  double initial_timeout=.05, local_timeout=.003, recovery_timeout=.02;
  double revolute_jump=.3, prismatic_jump=.1, axial_step=.05, axial_limit=6.283185307179586;
  double position_tolerance=.002, orientation_tolerance=.02;
  double preferred_reach=1.4, reach_weight=.1, normal_track_weight=.5;
  double diversity_weight=.2, linear_step=.01, rotation_step=.02;
  double joint_margin_weight=.01, self_clearance=.2, self_clearance_weight=.5;
  bool track_follow=true, axial_free=true;
  Eigen::Vector3d axial_axis=Eigen::Vector3d::UnitX();
};

struct SearchResult
{
  std::vector<std::vector<double>> positions;
  std::array<std::vector<double>,2> axial;
  size_t evaluated=0, reached=0;
};

struct SearchFailure:std::runtime_error
{
  size_t waypoint, evaluated;
  SearchFailure(size_t reached,size_t queries,const std::string & message):
    std::runtime_error(message),waypoint(reached),evaluated(queries) {}
};

class IKSearch
{
public:
  IKSearch(const planning_scene::PlanningScene & scene,const moveit::core::JointModelGroup * combined,
           std::array<const moveit::core::JointModelGroup *,2> groups,std::array<std::string,2> tips,
           std::array<std::string,2> tracks,SearchOptions options,std::function<void()> check,
           std::function<void(const moveit::core::RobotState &,const moveit::core::RobotState &)> edge,
           std::function<std::string(const moveit::core::RobotState &,const std::string &)> collision,
           std::function<void(size_t,const std::string &)> feedback):
    scene_(scene),model_(scene.getRobotModel()),combined_(combined),groups_(groups),tips_(tips),tracks_(tracks),
    options_(options),check_(check),edge_(edge),collision_(collision),feedback_(feedback)
  {}

  SearchResult run(const std::vector<Targets> & targets)
  {
    // Each arm has two useful freedoms (rail position and axial roll). A small
    // joint beam otherwise spends its alternatives on one arm and loses viable
    // branches for the other. Search each arm, then validate complete path pairs.
    std::array<ArmSearch,2> arms;
    std::array<std::exception_ptr,2> errors;
    auto worker=[&](size_t arm) {
      try {arms[arm]=runArm(targets,arm);}
      catch(...) {errors[arm]=std::current_exception(); partner_failed_=true;}
    };
    // Separate group plugins can run concurrently; one query per plugin at a time.
    auto first=std::async(std::launch::async,[&]{worker(0);});
    worker(1); first.get(); partner_failed_=false; check();
    size_t reached=0; std::string message;
    for(const auto error:errors) if(error) {
      try {std::rethrow_exception(error);}
      catch(const PartnerStopped &) {}
      catch(const SearchFailure & failure) {
        if(message.empty() || failure.waypoint>=reached) {reached=failure.waypoint; message=failure.what();}
      }
    }
    if(!message.empty()) throw SearchFailure(reached,evaluated_total_,message);
    struct Pair {size_t a,b; double cost;};
    std::vector<Pair> pairs;
    for(size_t a=0;a<arms[0].beam.size();++a) for(size_t b=0;b<arms[1].beam.size();++b)
      pairs.push_back({a,b,arms[0].history[arms[0].beam[a]].cost+arms[1].history[arms[1].beam[b]].cost});
    std::sort(pairs.begin(),pairs.end(),[](const auto & a,const auto & b){return a.cost<b.cost;});
    std::array<std::vector<std::vector<size_t>>,2> traces;
    for(size_t arm=0;arm<2;++arm) for(const auto last:arms[arm].beam) {
      std::vector<size_t> trace;
      for(size_t index=last;index!=none;index=arms[arm].history[index].parent) trace.push_back(index);
      std::reverse(trace.begin(),trace.end()); traces[arm].push_back(std::move(trace));
    }
    size_t furthest=0; std::string failure;
    for(const auto & pair:pairs) {
      SearchResult result; result.evaluated=arms[0].evaluated+arms[1].evaluated;
      moveit::core::RobotState previous(scene_.getCurrentState());
      bool valid=true;
      for(size_t i=0;i<targets.size();++i) {
        check(); moveit::core::RobotState state(scene_.getCurrentState());
        const auto & a=arms[0].history[traces[0][pair.a][i]];
        const auto & b=arms[1].history[traces[1][pair.b][i]];
        state.setJointGroupPositions(groups_[0],a.positions); state.setJointGroupPositions(groups_[1],b.positions); state.update();
        // This callback uses the original scene/ACM, including robot-robot
        // collision checks, and checks interpolated motion before accepting a pair.
        try {edge_(i?previous:state,state);}
        catch(const std::exception & error) {
          check(); valid=false;
          if(i>=furthest) {furthest=i; failure=error.what();}
          break;
        }
        state.copyJointGroupPositions(combined_,result.positions.emplace_back());
        result.axial[0].push_back(a.axial); result.axial[1].push_back(b.axial);
        previous=state;
      }
      if(valid) {result.reached=targets.size(); return result;}
    }
    throw SearchFailure(furthest,arms[0].evaluated+arms[1].evaluated,
        "Complete arm paths could not be paired without robot-robot collisions at waypoint "+
        std::to_string(furthest)+": "+failure);
  }

private:
  struct PartnerStopped:std::exception {};
  void check() {
    check_();
    if(partner_failed_) throw PartnerStopped();
  }
  static constexpr size_t none=std::numeric_limits<size_t>::max();
  struct Arm {std::vector<double> positions; double axial=0.,cost=0.; size_t parent=none;};
  struct ArmSearch {std::vector<Arm> history; std::vector<size_t> beam; size_t evaluated=0;};

  int branch(const Arm & state,size_t arm) const {
    const auto & joints=groups_[arm]->getActiveJointModels();
    if(joints.size()<6) return 0;
    const auto elbow=groups_[arm]->getVariableGroupIndex(joints[joints.size()-4]->getVariableNames()[0]);
    const auto wrist=groups_[arm]->getVariableGroupIndex(joints[joints.size()-2]->getVariableNames()[0]);
    return (state.positions[elbow]>=0.?1:0) | (state.positions[wrist]>=0.?2:0);
  }

  double postureDistance(const Arm & a,const Arm & b,size_t arm) const {
    double sum=0.; size_t variable=0;
    const auto & joints=groups_[arm]->getActiveJointModels();
    for(const auto joint:joints) {
      const double weight=joint==joints.back()?0.:(joint->getType()==moveit::core::JointModel::PRISMATIC?16.:.25);
      for(size_t j=0;j<joint->getVariableCount();++j,++variable)
        sum+=weight*std::pow(a.positions[variable]-b.positions[variable],2);
    }
    return std::sqrt(sum);
  }

  void validateArmEdge(const moveit::core::RobotState & from,const moveit::core::RobotState & to,size_t arm) {
    size_t steps=1;
    for(const auto joint:groups_[arm]->getActiveJointModels()) {
      const bool linear=joint->getType()==moveit::core::JointModel::PRISMATIC;
      const double distance=joint->distance(from.getJointPositions(joint),to.getJointPositions(joint));
      if(distance>(linear?options_.prismatic_jump:options_.revolute_jump)) throw std::runtime_error("IK joint jump at "+joint->getName());
      steps=std::max(steps,static_cast<size_t>(std::ceil(distance/(linear?options_.linear_step:options_.rotation_step))));
    }
    moveit::core::RobotState sample(from);
    for(size_t i=1;i<=steps;++i) {
      check(); from.interpolate(to,static_cast<double>(i)/steps,sample); sample.update();
      if(!sample.satisfiesBounds(groups_[arm],1e-6) || scene_.isStateColliding(sample,groups_[arm]->getName()))
        throw std::runtime_error("Arm interpolation is in collision: "+collision_(sample,groups_[arm]->getName()));
    }
  }

  ArmSearch runArm(const std::vector<Targets> & targets,size_t arm) {
    ArmSearch result;
    const auto & current=scene_.getCurrentState();
    for(size_t waypoint=0;waypoint<targets.size();++waypoint) {
      check(); std::string failure;
      std::vector<Arm> pool;
      const size_t parents=waypoint?result.beam.size():1;
      for(size_t parent=0;parent<parents;++parent) {
        moveit::core::RobotState previous(current);
        size_t predecessor=none; double angle=0.,previous_cost=0.;
        if(waypoint) {
          predecessor=result.beam[parent]; const auto & entry=result.history[predecessor];
          previous.setJointGroupPositions(groups_[arm],entry.positions); previous.update();
          angle=entry.axial; previous_cost=entry.cost;
        }
        auto solutions=candidates(previous,targets[waypoint][arm],arm,angle,waypoint,result.evaluated,failure);
        for(auto & entry:solutions) {
          entry.parent=predecessor; entry.cost=waypoint?.9*previous_cost+.1*entry.cost:entry.cost;
          pool.push_back(std::move(entry));
        }
      }
      std::vector<Arm> chosen;
      while(!pool.empty() && chosen.size()<options_.width) {
        auto score=[&](const Arm & entry) {
          double nearest=2.;
          for(const auto & other:chosen) nearest=std::min(nearest,postureDistance(entry,other,arm));
          return entry.cost-(chosen.empty()?0.:options_.diversity_weight*nearest);
        };
        auto novel_branch=[&](const Arm & entry) {
          return std::none_of(chosen.begin(),chosen.end(),[&](const auto & other){return branch(entry,arm)==branch(other,arm);});
        };
        auto best=std::min_element(pool.begin(),pool.end(),[&](const auto & a,const auto & b){
          const bool novel_a=novel_branch(a),novel_b=novel_branch(b);
          if(novel_a!=novel_b) return novel_a;
          return score(a)<score(b);
        });
        Arm entry=std::move(*best); pool.erase(best); check();
        if(std::any_of(chosen.begin(),chosen.end(),[&](const auto & other){
            double sum=0.; for(size_t j=0;j<entry.positions.size();++j) sum+=std::pow(entry.positions[j]-other.positions[j],2);
            return sum<1e-8;})) continue;
        moveit::core::RobotState state(current); state.setJointGroupPositions(groups_[arm],entry.positions); state.update();
        if(waypoint) {
          moveit::core::RobotState previous(current);
          previous.setJointGroupPositions(groups_[arm],result.history[entry.parent].positions); previous.update();
          try {validateArmEdge(previous,state,arm);}
          catch(const std::exception & error) {check(); failure=error.what(); continue;}
        }
        chosen.push_back(std::move(entry));
      }
      if(chosen.empty()) {
        std::unordered_set<std::string> near_limits;
        const auto & names=groups_[arm]->getVariableNames();
        for(const auto index:result.beam) {
          const auto & values=result.history[index].positions;
          for(size_t j=0;j<names.size();++j) {
            const auto & bound=model_->getVariableBounds(names[j]);
            if(bound.position_bounded_ && std::min(values[j]-bound.min_position_,bound.max_position_-values[j])<1e-4)
              near_limits.insert(names[j]);
          }
        }
        if(!near_limits.empty()) {
          if(!failure.empty()) failure+="; ";
          failure+="tracked postures reached joint limits:";
          for(const auto & name:near_limits) failure+=" "+name;
        }
        throw SearchFailure(waypoint,result.evaluated,groups_[arm]->getName()+" continuous IK search exhausted at waypoint "+
            std::to_string(waypoint)+"/"+std::to_string(targets.size())+": "+
            (failure.empty()?"no IK within continuity limits":failure));
      }
      result.beam.clear();
      for(auto & entry:chosen) {result.beam.push_back(result.history.size()); result.history.push_back(std::move(entry));}
      if(waypoint%20==0 || waypoint+1==targets.size())
        feedback_(waypoint+1,groups_[arm]->getName()+": tracking "+std::to_string(result.beam.size())+" posture alternatives");
    }
    return result;
  }

  double cost(const moveit::core::RobotState & state,const moveit::core::RobotState & previous,size_t arm,bool initial) {
    double result=0.;
    for(const auto joint:groups_[arm]->getActiveJointModels()) {
      const bool linear=joint->getType()==moveit::core::JointModel::PRISMATIC;
      const double scale=initial?1.:(linear?options_.prismatic_jump:options_.revolute_jump);
      result+=(initial?.0002:.01)*std::pow(joint->distance(state.getJointPositions(joint),previous.getJointPositions(joint))/scale,2);
      const auto & bounds=joint->getVariableBounds();
      for(size_t i=0;i<joint->getVariableCount();++i) {
        if (!bounds[i].position_bounded_) continue;
        const double q=state.getVariablePosition(joint->getVariableNames()[i]);
        const double span=bounds[i].max_position_-bounds[i].min_position_;
        const double margin=std::min(q-bounds[i].min_position_,bounds[i].max_position_-q)/span;
        result+=options_.joint_margin_weight/(std::max(0.,margin)+.02);
      }
    }
    const auto & joints=groups_[arm]->getActiveJointModels();
    if (joints.size()>=4) {
      const Eigen::Vector3d shoulder=state.getGlobalLinkTransform(joints[2]->getChildLinkModel()).translation();
      const Eigen::Vector3d wrist=state.getGlobalLinkTransform(joints.back()->getChildLinkModel()).translation();
      result+=options_.reach_weight*std::pow((wrist-shoulder).norm()-options_.preferred_reach,2);
    }
    const auto track=model_->getJointModel(tracks_[arm]);
    if(options_.track_follow && track && track->getVariableCount()==1 && joints.size()>=4) {
      const Eigen::Isometry3d inverse=state.getGlobalLinkTransform(track->getParentLinkModel()).inverse();
      const Eigen::Vector3d shoulder=inverse*state.getGlobalLinkTransform(joints[2]->getChildLinkModel()).translation();
      const Eigen::Vector3d wrist=inverse*state.getGlobalLinkTransform(joints.back()->getChildLinkModel()).translation();
      const Eigen::Vector3d axis=inverse.linear()*state.getGlobalLinkTransform(tips_[arm]).linear()*options_.axial_axis;
      result+=options_.normal_track_weight*std::pow((wrist-shoulder).x()-axis.x()*options_.preferred_reach,2);
    }
    collision_detection::DistanceRequest request; collision_detection::DistanceResult distance;
    request.group_name=groups_[arm]->getName(); request.enableGroup(model_);
    request.acm=&scene_.getAllowedCollisionMatrix(); request.distance_threshold=options_.self_clearance;
    scene_.getCollisionEnv()->distanceSelf(request,distance,state);
    result+=options_.self_clearance_weight*(1.-std::clamp(distance.minimum_distance.distance/options_.self_clearance,0.,1.));
    return result;
  }

  std::vector<Arm> candidates(const moveit::core::RobotState & previous,const Eigen::Isometry3d & nominal,
                              size_t arm,double previous_angle,size_t waypoint,size_t & evaluated,std::string & failure)
  {
    const bool initial=waypoint==0;
    std::vector<Arm> result;
    const size_t ordinary=options_.axial_free?10:7;
    const size_t count=initial?options_.initial_samples:ordinary+4;
    for(size_t sample=0;sample<count;++sample) {
      check();
      if(!initial && sample>=ordinary && !result.empty()) break;
      double angle=previous_angle;
      if (options_.axial_free) {
        if (initial) {
          const int index=static_cast<int>(sample%12);
          angle=(index<=6?index:index-12)*(3.141592653589793/6.);
        } else {
          // Transport the previous physical tool frame with the changing spray
          // normal. Nominal drawing tangents can spin/flip even on a smooth path;
          // constraining their arbitrary roll traps otherwise reachable wrists.
          const Eigen::Matrix3d previous_rotation=previous.getGlobalLinkTransform(tips_[arm]).linear();
          const auto old_axis=previous_rotation*options_.axial_axis;
          const auto new_axis=nominal.linear()*options_.axial_axis;
          const Eigen::Matrix3d transported=Eigen::Quaterniond::FromTwoVectors(old_axis,new_axis).toRotationMatrix()*previous_rotation;
          const Eigen::Quaterniond relative(nominal.linear().transpose()*transported);
          angle=2.*std::atan2(relative.vec().dot(options_.axial_axis),relative.w());
          if(sample==1) angle+=options_.axial_step;
          if(sample==2) angle-=options_.axial_step;
          if(sample==5) angle=previous_angle;
        }
      }
      if(!initial && options_.axial_free && sample>=ordinary+2)
        angle+=(sample%2==0?1.:-1.)*.01;
      // Relative roll is periodic even when the nominal drawing frame spins.
      // Joint continuity is enforced on the physical states, not this coordinate.
      angle=std::remainder(angle,6.283185307179586);
      if (std::abs(angle)>options_.axial_limit+1e-8) continue;
      Eigen::Isometry3d target=nominal;
      target.linear()=nominal.linear()*Eigen::AngleAxisd(angle,options_.axial_axis).toRotationMatrix();
      moveit::core::RobotState state(previous);
      if (initial && sample) {state.setToRandomPositions(groups_[arm]); state.update();}
      const auto track=model_->getJointModel(tracks_[arm]);
      if (options_.track_follow && track && track->getVariableCount()==1) {
        const auto inverse=state.getGlobalLinkTransform(track->getParentLinkModel()).inverse();
        const auto name=track->getVariableNames()[0];
        double q=state.getVariablePosition(name)+(inverse*nominal.translation()).x()-
                 (inverse*state.getGlobalLinkTransform(tips_[arm]).translation()).x();
        const auto & active=groups_[arm]->getActiveJointModels();
        if (active.size()>=4) {
          const auto wrist_link=active.back()->getChildLinkModel();
          const Eigen::Isometry3d tip_to_wrist=state.getGlobalLinkTransform(tips_[arm]).inverse()*state.getGlobalLinkTransform(wrist_link);
          const Eigen::Vector3d desired_wrist=inverse*(target*tip_to_wrist).translation();
          const Eigen::Vector3d shoulder=inverse*state.getGlobalLinkTransform(active[2]->getChildLinkModel()).translation();
          const double reach_x=std::sqrt(std::max(0.,options_.preferred_reach*options_.preferred_reach-
              std::pow(desired_wrist.y()-shoulder.y(),2)-std::pow(desired_wrist.z()-shoulder.z(),2)));
          const double center=desired_wrist.x()-(shoulder.x()-state.getVariablePosition(name));
          std::array<double,2> preferred{center-reach_x,center+reach_x};
          const Eigen::Vector3d axis=inverse.linear()*target.linear()*options_.axial_axis;
          const double normal_goal=center-axis.x()*options_.preferred_reach;
          if (std::abs(preferred[0]-q)>std::abs(preferred[1]-q)) std::swap(preferred[0],preferred[1]);
          if (initial && sample) q=(sample/12)%3==2?normal_goal:preferred[(sample/12)%2];
          else if (!initial && (sample==3 || sample==4 || (!options_.axial_free && sample==2))) {
            const auto goal=sample==4?normal_goal:preferred[0];
            q=state.getVariablePosition(name)+std::clamp(goal-state.getVariablePosition(name),
                -options_.prismatic_jump*.5,options_.prismatic_jump*.5);
          }
        }
        // Also sample both rail directions. A normal/reach heuristic alone
        // can steer every branch into the same wrist limit around a roof corner.
        if(!initial && ((options_.axial_free && (sample==6 || sample==7)) || (!options_.axial_free && (sample==3 || sample==4))))
          q=previous.getVariablePosition(name)+(sample%2==0?1.:-1.)*options_.prismatic_jump*.5;
        if(!initial && sample>=ordinary-2) {
          const double follow=previous.getVariablePosition(name)+(inverse*nominal.translation()).x()-
              (inverse*previous.getGlobalLinkTransform(tips_[arm]).translation()).x();
          q=follow;
          if(sample<ordinary+2) q+=(sample%2==0?1.:-1.)*options_.prismatic_jump*(sample<ordinary?.05:.15);
        }
        const auto & bounds=track->getVariableBounds()[0];
        state.setVariablePosition(name,std::clamp(q,bounds.min_position_,bounds.max_position_)); state.update();
      }
      const moveit::core::GroupStateValidityCallbackFn valid=[this,&failure](moveit::core::RobotState * candidate,
          const moveit::core::JointModelGroup * group,const double * values) {
        candidate->setJointGroupPositions(group,values); candidate->update();
        if (scene_.isStateColliding(*candidate,group->getName())) {
          if (failure.empty()) failure=collision_(*candidate,group->getName());
          return false;
        }
        return candidate->satisfiesBounds(group,1e-6);
      };
      ++evaluated; ++evaluated_total_;
      bool solved;
      if (initial) solved=state.setFromIK(groups_[arm],target,tips_[arm],options_.initial_timeout,valid);
      else {
        std::vector<double> consistency;
        for(const auto joint:groups_[arm]->getActiveJointModels())
          for(size_t i=0;i<joint->getVariableCount();++i)
            consistency.push_back(joint->getType()==moveit::core::JointModel::PRISMATIC?
              options_.prismatic_jump*.5:options_.revolute_jump);
        solved=state.setFromIK(groups_[arm],target,tips_[arm],consistency,
            sample>=ordinary?std::max(options_.local_timeout,options_.recovery_timeout):options_.local_timeout,valid);
      }
      if (!solved) continue;
      state.update(); const auto actual=state.getGlobalLinkTransform(tips_[arm]);
      if ((actual.translation()-target.translation()).norm()>options_.position_tolerance ||
          Eigen::Quaterniond(actual.linear()).angularDistance(Eigen::Quaterniond(target.linear()))>options_.orientation_tolerance) continue;
      Arm solution; state.copyJointGroupPositions(groups_[arm],solution.positions);
      solution.axial=angle; solution.cost=cost(state,previous,arm,initial);
      if (std::any_of(result.begin(),result.end(),[&](const auto & other){
          double delta=0.; for(size_t i=0;i<other.positions.size();++i) delta+=std::pow(other.positions[i]-solution.positions[i],2);
          return delta<1e-8;})) continue;
      result.push_back(std::move(solution));
    }
    std::sort(result.begin(),result.end(),[](const auto & a,const auto & b){return a.cost<b.cost;});
    if (initial && result.size()>options_.width*3) result.resize(options_.width*3);
    return result;
  }

  const planning_scene::PlanningScene & scene_; moveit::core::RobotModelConstPtr model_;
  const moveit::core::JointModelGroup * combined_;
  std::array<const moveit::core::JointModelGroup *,2> groups_;
  std::array<std::string,2> tips_,tracks_; SearchOptions options_;
  std::atomic<bool> partner_failed_{false};
  std::atomic<size_t> evaluated_total_{0};
  std::function<void()> check_;
  std::function<void(const moveit::core::RobotState &,const moveit::core::RobotState &)> edge_;
  std::function<std::string(const moveit::core::RobotState &,const std::string &)> collision_;
  std::function<void(size_t,const std::string &)> feedback_;
};
}

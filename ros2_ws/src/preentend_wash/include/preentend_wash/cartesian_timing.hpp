#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/duration.hpp>

namespace preentend_wash
{
struct TimingLimits {
  double linear=.2, angular=1., velocity_scaling=1., acceleration_scaling=1.;
};
struct TimingResult {
  moveit_msgs::msg::RobotTrajectory trajectory;
  double duration=0., max_linear=0., max_angular=0.;
};

// Positions + these derivatives are consumed as cubic Hermite splines by JTC.
struct CubicSegment {
  Eigen::VectorXd a,b,c,d;
  double h;
  CubicSegment(const Eigen::VectorXd & q0,const Eigen::VectorXd & q1,
      const Eigen::VectorXd & v0,const Eigen::VectorXd & v1,double dt):
    a(2.*q0-2.*q1+dt*(v0+v1)),b(-3.*q0+3.*q1-dt*(2.*v0+v1)),c(dt*v0),d(q0),h(dt) {}
  Eigen::VectorXd position(double u) const {return ((a*u+b)*u+c)*u+d;}
  Eigen::VectorXd velocity(double u) const {return (3.*a*u*u+2.*b*u+c)/h;}
  Eigen::VectorXd acceleration(double u) const {return (6.*a*u+2.*b)/(h*h);}
  double jointFactor(const Eigen::VectorXd & vmax,const Eigen::VectorXd & amax) const {
    double factor=1.;
    for(Eigen::Index j=0;j<a.size();++j) {
      double speed=std::max(std::abs(c[j]),std::abs(3.*a[j]+2.*b[j]+c[j]))/h;
      if(std::abs(a[j])>1e-15) {
        double u=-b[j]/(3.*a[j]);
        if(u>0. && u<1.) speed=std::max(speed,std::abs(3.*a[j]*u*u+2.*b[j]*u+c[j])/h);
      }
      const double accel=std::max(std::abs(2.*b[j]),std::abs(6.*a[j]+2.*b[j]))/(h*h);
      factor=std::max({factor,speed/vmax[j],std::sqrt(accel/amax[j])});
    }
    return factor;
  }
};

inline std::vector<Eigen::VectorXd> monotoneVelocities(
    const std::vector<Eigen::VectorXd> & q,const std::vector<double> & dt)
{
  std::vector<Eigen::VectorXd> v(q.size(),Eigen::VectorXd::Zero(q.front().size()));
  for(size_t i=1;i+1<q.size();++i) {
    for(Eigen::Index j=0;j<q[i].size();++j) {
      const double before=(q[i][j]-q[i-1][j])/dt[i-1],after=(q[i+1][j]-q[i][j])/dt[i];
      if(before*after<=0.) continue;
      const double w1=2.*dt[i]+dt[i-1],w2=dt[i]+2.*dt[i-1];
      v[i][j]=(w1+w2)/(w1/before+w2/after);
    }
  }
  return v;
}

// A*x[i] + B*x[i+1] <= C, where x is squared scalar path speed.
struct PathConstraint {double a,b,c;};
inline double controllableSpeed(double cap,double next,const std::vector<PathConstraint> & rows) {
  std::vector<Eigen::Vector2d> polygon{{0.,0.},{cap,0.},{cap,next},{0.,next}};
  for(const auto & row:rows) {
    std::vector<Eigen::Vector2d> clipped;
    for(size_t j=0;j<polygon.size();++j) {
      const auto & p=polygon[j]; const auto & q=polygon[(j+1)%polygon.size()];
      const double dp=row.a*p.x()+row.b*p.y()-row.c,dq=row.a*q.x()+row.b*q.y()-row.c;
      if(dp<=1e-14) clipped.push_back(p);
      if((dp<=0.)!=(dq<=0.)) clipped.push_back(p+(q-p)*(dp/(dp-dq)));
    }
    polygon=std::move(clipped);
    if(polygon.empty()) throw std::runtime_error("Empty controllable path-speed interval");
  }
  double maximum=0.;for(const auto & point:polygon) maximum=std::max(maximum,point.x());
  return maximum*(1.-1e-9);
}

inline TimingResult retimeCartesian(const planning_scene::PlanningScene & scene,
    const moveit::core::JointModelGroup * combined,
    const std::array<const moveit::core::JointModelGroup *,2> & arms,
    const std::array<std::string,2> & tips,
    const moveit_msgs::msg::RobotTrajectory & input,TimingLimits limits,
    const std::function<void()> & check)
{
  for(double value:{limits.linear,limits.angular,limits.velocity_scaling,limits.acceleration_scaling})
    if(!std::isfinite(value) || value<=0.) throw std::runtime_error("Timing limits must be finite and positive");
  if(limits.velocity_scaling>1. || limits.acceleration_scaling>1.) throw std::runtime_error("Joint scaling must be <=1");
  if(!input.multi_dof_joint_trajectory.points.empty()) throw std::runtime_error("Cartesian timing requires a fixed base");
  const auto model=scene.getRobotModel(); const auto & names=combined->getVariableNames();
  const auto & source=input.joint_trajectory;
  const size_t count=source.points.size(),joints=names.size();
  if(count<2 || count>200000 || source.joint_names.size()!=joints) throw std::runtime_error("Invalid trajectory size");
  std::vector<size_t> indices;
  for(const auto & name:names) {
    if(std::count(source.joint_names.begin(),source.joint_names.end(),name)!=1)
      throw std::runtime_error("Retimed trajectory must command every combined-group joint exactly once");
    indices.push_back(std::find(source.joint_names.begin(),source.joint_names.end(),name)-source.joint_names.begin());
  }
  Eigen::VectorXd vmax(joints),amax(joints);
  for(size_t j=0;j<joints;++j) {
    const auto & bound=model->getVariableBounds(names[j]);
    if(!bound.velocity_bounded_ || !bound.acceleration_bounded_) throw std::runtime_error("Joint motion limit absent: "+names[j]);
    vmax[j]=bound.max_velocity_*limits.velocity_scaling;amax[j]=bound.max_acceleration_*limits.acceleration_scaling;
    if(vmax[j]<=0. || amax[j]<=0.) throw std::runtime_error("Invalid joint motion limits");
  }
  std::array<std::vector<size_t>,2> arm_indices;
  for(size_t arm=0;arm<2;++arm) for(const auto & name:arms[arm]->getVariableNames())
    arm_indices[arm].push_back(combined->getVariableGroupIndex(name));
  moveit::core::RobotState state(scene.getCurrentState());
  auto tcpSpeeds=[&](const Eigen::VectorXd & position,const Eigen::VectorXd & velocity) {
    state.setJointGroupPositions(combined,position.data());state.update();
    Eigen::Vector2d speed=Eigen::Vector2d::Zero();
    for(size_t arm=0;arm<2;++arm) {
      Eigen::MatrixXd jacobian;Eigen::VectorXd rates(arm_indices[arm].size());
      for(size_t j=0;j<arm_indices[arm].size();++j) rates[j]=velocity[arm_indices[arm][j]];
      if(!state.getJacobian(arms[arm],model->getLinkModel(tips[arm]),Eigen::Vector3d::Zero(),jacobian))
        throw std::runtime_error("Could not compute TCP Jacobian");
      const Eigen::VectorXd twist=jacobian*rates;
      speed.x()=std::max(speed.x(),twist.head(3).norm());speed.y()=std::max(speed.y(),twist.tail(3).norm());
    }
    return speed;
  };
  auto speedCap=[&](const Eigen::VectorXd & position,const Eigen::VectorXd & tangent) {
    double cap=1e6;
    for(size_t j=0;j<joints;++j) if(std::abs(tangent[j])>1e-12)
      cap=std::min(cap,std::pow(vmax[j]/tangent[j],2));
    const Eigen::Vector2d speed=tcpSpeeds(position,tangent);
    if(speed.x()>1e-12) cap=std::min(cap,std::pow(limits.linear*.98/speed.x(),2));
    if(speed.y()>1e-12) cap=std::min(cap,std::pow(limits.angular*.98/speed.y(),2));
    return cap;
  };
  std::vector<Eigen::VectorXd> positions,velocities;
  std::vector<double> times;
  auto append=[&](const Eigen::VectorXd & q,const Eigen::VectorXd & v,double time) {
    if(positions.size()>=200000 || !std::isfinite(time) || time>1e8) throw std::runtime_error("Retimed trajectory exceeds size/duration limit");
    positions.push_back(q);velocities.push_back(v);times.push_back(time);
  };
  auto solveChunk=[&](const std::vector<Eigen::VectorXd> & q) {
    check();
    if(q.size()==1) {if(positions.empty()) append(q.front(),Eigen::VectorXd::Zero(joints),0.);return;}
    std::vector<double> ds;
    for(size_t i=1;i<q.size();++i) ds.push_back((q[i]-q[i-1]).norm());
    auto tangent=monotoneVelocities(q,ds);
    tangent.front()=(q[1]-q[0])/ds.front();tangent.back()=(q.back()-q[q.size()-2])/ds.back();
    struct Cell {std::vector<PathConstraint> rows;double ds,u0,u1;size_t path;};
    std::vector<Cell> cells;std::vector<CubicSegment> curves;std::vector<Eigen::VectorXd> points,derivatives;std::vector<double> caps;
    points.push_back(q.front());derivatives.push_back(tangent.front());caps.push_back(speedCap(points.back(),derivatives.back()));
    for(size_t i=0;i<ds.size();++i) {
      check();const CubicSegment path(q[i],q[i+1],tangent[i],tangent[i+1],ds[i]);
      curves.push_back(path);
      const size_t steps=std::max<size_t>(q.size()==2?2:1,std::ceil((q[i+1]-q[i]).cwiseAbs().maxCoeff()/.02));
      for(size_t k=0;k<steps;++k) {
        Cell cell;cell.ds=ds[i]/steps;cell.path=i;cell.u0=static_cast<double>(k)/steps;cell.u1=static_cast<double>(k+1)/steps;
        auto add=[&](double a,double b,double c) {
          const double norm=std::max(std::abs(a),std::abs(b));
          if(norm>1e-15) cell.rows.push_back({a/norm,b/norm,c/norm});
        };
        for(double fraction:{0.,.25,.5,.75,1.}) {
          const double u=(k+fraction)/steps;
          const Eigen::VectorXd p=path.position(u),v=path.velocity(u),a=path.acceleration(u);
          const double cap=speedCap(p,v);
          add(1.-fraction,fraction,cap);
          for(size_t j=0;j<joints;++j) {
            const double left=a[j]*(1.-fraction)-v[j]/(2.*cell.ds);
            const double right=a[j]*fraction+v[j]/(2.*cell.ds);
            add(left,right,amax[j]*.95);add(-left,-right,amax[j]*.95);
          }
        }
        const double u=static_cast<double>(k+1)/steps;
        points.push_back(path.position(u));derivatives.push_back(path.velocity(u));
        caps.push_back(speedCap(points.back(),derivatives.back()));cells.push_back(std::move(cell));
      }
    }
    std::vector<double> controllable(points.size(),0.),x(points.size(),0.);
    // Backward reachability guarantees that the forward speed profile can stop.
    for(size_t i=cells.size();i-->0;) {
      check();controllable[i]=controllableSpeed(caps[i],controllable[i+1],cells[i].rows);
    }
    for(size_t i=0;i<cells.size();++i) {
      double lower=0.,upper=controllable[i+1];
      for(const auto & row:cells[i].rows) {
        const double rhs=row.c-row.a*x[i];
        if(row.b>1e-15) upper=std::min(upper,rhs/row.b);
        else if(row.b< -1e-15) lower=std::max(lower,rhs/row.b);
        else if(rhs< -1e-10) throw std::runtime_error("Infeasible scalar acceleration constraint");
      }
      if(upper<lower-1e-8 || upper< -1e-10) throw std::runtime_error("Infeasible controllable speed profile");
      x[i+1]=std::max(0.,std::max(lower,upper*(1.-1e-9)));
    }
    x.back()=0.;
    double time=times.empty()?0.:times.back();
    if(positions.empty()) append(points.front(),Eigen::VectorXd::Zero(joints),time);
    for(size_t i=0;i<cells.size();++i) {
      const double denominator=std::sqrt(x[i])+std::sqrt(x[i+1]);
      if(denominator<1e-12) throw std::runtime_error("Path cannot traverse a zero-speed interval");
      const double h=2.*cells[i].ds/denominator;
      const double acceleration=(x[i+1]-x[i])/(2.*cells[i].ds);
      auto sample=[&](double fraction) {
        const double t=h*fraction;
        const double distance=std::sqrt(x[i])*t+.5*acceleration*t*t;
        const double u=cells[i].u0+(cells[i].u1-cells[i].u0)*std::clamp(distance/cells[i].ds,0.,1.);
        const auto & curve=curves[cells[i].path];
        const Eigen::VectorXd p=curve.position(u);
        Eigen::VectorXd v=curve.velocity(u)*std::max(0.,std::sqrt(x[i])+acceleration*t);
        if(i+1==cells.size() && fraction==1.) v.setZero();
        return std::pair<Eigen::VectorXd,Eigen::VectorXd>(p,v);
      };
      // Refine only where a cubic controller segment cannot accurately follow
      // the continuous path-speed profile. Avoid slowing the entire route.
      size_t subdivisions=1;
      for(;subdivisions<16;subdivisions*=2) {
        bool valid=true;
        for(size_t k=0;k<subdivisions;++k) {
          auto a=sample(static_cast<double>(k)/subdivisions),b=sample(static_cast<double>(k+1)/subdivisions);
          const CubicSegment segment(a.first,b.first,a.second,b.second,h/subdivisions);
          if(segment.jointFactor(vmax,amax)>1.001) {valid=false;break;}
          for(double fraction:{0.,.5,1.}) {
            const Eigen::Vector2d speed=tcpSpeeds(segment.position(fraction),segment.velocity(fraction));
            if(speed.x()>limits.linear || speed.y()>limits.angular || !state.satisfiesBounds(combined,1e-6)) valid=false;
          }
        }
        if(valid) break;
      }
      for(size_t k=1;k<=subdivisions;++k) {
        const double fraction=static_cast<double>(k)/subdivisions;
        auto value=sample(fraction);append(value.first,value.second,time+h*fraction);
      }
      time+=h;
    }
  };
  std::vector<Eigen::VectorXd> chunk;double previous_time=0.;
  for(size_t i=0;i<count;++i) {
    check();const auto & point=source.points[i];
    if(point.positions.size()!=joints) throw std::runtime_error("Invalid position count");
    Eigen::VectorXd q(joints);for(size_t j=0;j<joints;++j) q[j]=point.positions[indices[j]];
    if(!q.allFinite()) throw std::runtime_error("Nonfinite joint position");
    state.setJointGroupPositions(combined,q.data());state.update();
    if(!state.satisfiesBounds(combined,1e-6)) throw std::runtime_error("Input position outside joint bounds");
    const double time=rclcpp::Duration(point.time_from_start).seconds();
    if(time<previous_time) throw std::runtime_error("Input timestamps decrease");
    if(!chunk.empty() && (q-chunk.back()).norm()<1e-8) {
      solveChunk(chunk);append(q,Eigen::VectorXd::Zero(joints),times.back()+std::max(.001,time-previous_time));chunk.clear();
    }
    chunk.push_back(std::move(q));previous_time=time;
  }
  solveChunk(chunk);
  TimingResult result;double scale=1.;
  // Verify the exact cubic controller interpolation, not only waypoint chords.
  for(size_t i=0;i+1<positions.size();++i) {
    check();const CubicSegment segment(positions[i],positions[i+1],velocities[i],velocities[i+1],times[i+1]-times[i]);
    scale=std::max(scale,segment.jointFactor(vmax,amax));
    const size_t steps=std::max<size_t>(8,std::ceil((positions[i+1]-positions[i]).cwiseAbs().maxCoeff()/.005));
    for(size_t k=0;k<=steps;++k) {
      const double u=static_cast<double>(k)/steps;
      const Eigen::VectorXd q=segment.position(u),v=segment.velocity(u);
      const Eigen::Vector2d speed=tcpSpeeds(q,v);
      result.max_linear=std::max(result.max_linear,speed.x());result.max_angular=std::max(result.max_angular,speed.y());
      scale=std::max({scale,speed.x()/limits.linear,speed.y()/limits.angular});
      if(!state.satisfiesBounds(combined,1e-6) || scene.isStateColliding(state,combined->getName()))
        throw std::runtime_error("Retimed controller spline is in collision or outside joint bounds");
    }
  }
  scale*=1.001;result.max_linear/=scale;result.max_angular/=scale;
  auto & output=result.trajectory.joint_trajectory;output.joint_names=names;
  for(size_t i=0;i<positions.size();++i) {
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(positions[i].data(),positions[i].data()+joints);
    const Eigen::VectorXd v=velocities[i]/scale;point.velocities.assign(v.data(),v.data()+joints);
    point.time_from_start=rclcpp::Duration::from_seconds(times[i]*scale);output.points.push_back(std::move(point));
  }
  result.duration=times.back()*scale;return result;
}
}

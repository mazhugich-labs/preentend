"""Join a planned approach and coordinated wash without changing joint order or timing."""
import copy
import math
from builtin_interfaces.msg import Duration


def seconds(value):
    return value.sec+value.nanosec*1e-9


def duration(value):
    nanoseconds=round(value*1e9)
    return Duration(sec=nanoseconds//1000000000,nanosec=nanoseconds%1000000000)


def combine(approach,wash,hold=.25,tolerance=.01):
    if approach.multi_dof_joint_trajectory.points or wash.multi_dof_joint_trajectory.points:
        raise ValueError('Wash requires a fixed-base joint trajectory')
    target=wash.joint_trajectory
    if len(target.points)<2 or len(set(target.joint_names))!=len(target.joint_names):
        raise ValueError('Wash trajectory is empty or has duplicate joints')
    if not approach.joint_trajectory.points:
        result=copy.deepcopy(wash)
    else:
        result=copy.deepcopy(approach)
        names=result.joint_trajectory.joint_names
        if set(names)!=set(target.joint_names):
            raise ValueError('Approach and wash do not command the same joints')
        indices=[target.joint_names.index(name) for name in names]
        first=[target.points[0].positions[i] for i in indices]
        if any(abs(a-b)>tolerance for a,b in zip(result.joint_trajectory.points[-1].positions,first)):
            raise ValueError('Approach does not finish at the wash start state')
        offset=seconds(result.joint_trajectory.points[-1].time_from_start)+hold
        result.joint_trajectory.points[-1].velocities=[0.]*len(names)
        result.joint_trajectory.points[-1].accelerations=[0.]*len(names)
        for index,value in enumerate(target.points):
            point=copy.deepcopy(value)
            for field in ('positions','velocities','accelerations','effort'):
                values=getattr(point,field)
                if values:
                    setattr(point,field,[values[i] for i in indices])
            point.time_from_start=duration(offset+seconds(value.time_from_start))
            if index==0:
                point.velocities=[0.]*len(names)
                point.accelerations=[0.]*len(names)
            result.joint_trajectory.points.append(point)
    n=len(result.joint_trajectory.joint_names)
    previous=-1.
    for point in result.joint_trajectory.points:
        time=seconds(point.time_from_start)
        if time<=previous or not math.isfinite(time) or time<0:
            raise ValueError('Joint trajectory timestamps must increase')
        for field in ('positions','velocities','accelerations'):
            values=getattr(point,field)
            if (field=='positions' or values) and (len(values)!=n or not all(math.isfinite(x) for x in values)):
                raise ValueError('Invalid joint trajectory '+field)
        previous=time
    result.joint_trajectory.header.stamp.sec=0
    result.joint_trajectory.header.stamp.nanosec=0
    return result

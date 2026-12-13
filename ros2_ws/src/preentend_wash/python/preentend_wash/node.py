"""Independent wash action: merge, paired IK, approach planning, then one execution."""
import copy
import json
import math
import signal
import threading
import time
import uuid
from datetime import datetime,timezone
from pathlib import Path
import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.serialization import serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import SetParametersResult
from preentend_wash.srv import RetimeTrajectory
from moveit_msgs.action import MoveGroup,ExecuteTrajectory
from moveit_msgs.msg import RobotState,Constraints,JointConstraint,DisplayTrajectory,MoveItErrorCodes
from trajectory_msgs.msg import JointTrajectory
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker,MarkerArray
from geometry_msgs.msg import Point
from preentend_planner.action import PlanSurface
from preentend_planner.msg import SurfaceTrajectories
from preentend_planner.engine import atomic_json
from preentend_planner.ros_io import paths_for,header_for
from preentend_wash.action import Wash,BuildWashTrajectory
from .routes import merge_routes,apply_axial_rotations,pass_ranges
from .trajectory import combine,seconds


class MoveItActionError(RuntimeError):
    def __init__(self,kind,code):
        self.code=code
        super().__init__(kind+' failed: MoveIt error '+str(code))


class WashServer(Node):
    def __init__(self):
        super().__init__('action_wash')
        defaults=dict(robot_1_side='left',robot_2_side='right',front_endpoint='start',point_spacing=.02,
            angular_spacing=.05,endpoint_tolerance=1e-5,max_waypoints=20000,combined_group='preentend',
            tcp_rotation_rpy=[0.,-math.pi/2,0.],allow_reposition_between_passes=True,tcp_y_tangent=True,
            velocity_scaling=1.,acceleration_scaling=1.,cartesian_speed=.2,angular_speed=1.,planning_timeout=300.,dependency_timeout=15.,
            execution_timeout=3600.,approach_planning_time=15.,approach_planning_attempts=5,transfer_planning_retries=3,
            controller_names=['/preentend_controller'])
        self.config={key:self.declare_parameter(key,value).value for key,value in defaults.items()}
        for name in ('planning_timeout','dependency_timeout','execution_timeout','approach_planning_time','cartesian_speed','angular_speed','velocity_scaling','acceleration_scaling'):
            if not math.isfinite(self.config[name]) or self.config[name]<=0:
                raise ValueError(name+' must be finite and positive')
        if not 1<=self.config['transfer_planning_retries']<=10:
            raise ValueError('transfer_planning_retries must be in [1,10]')
        if self.config['velocity_scaling']>1. or self.config['acceleration_scaling']>1.:
            raise ValueError('Joint scaling factors must be <=1')
        self.add_on_set_parameters_callback(self.validate_speed_parameters)
        self.group=ReentrantCallbackGroup()
        self.action_clients={
            'surface':ActionClient(self,PlanSurface,'/action_plan_surface',callback_group=self.group),
            'joints':ActionClient(self,BuildWashTrajectory,'build_wash_trajectory',callback_group=self.group),
            'approach':ActionClient(self,MoveGroup,'/move_action',callback_group=self.group),
            'execute':ActionClient(self,ExecuteTrajectory,'/execute_trajectory',callback_group=self.group)}
        self.retime_client=self.create_client(RetimeTrajectory,'retime_wash_trajectory',callback_group=self.group)
        self.lock=threading.RLock()
        self.busy=False; self.unresolved=False
        self.stop=threading.Event(); self.closing=threading.Event()
        self.active=None
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.paths_pub=self.create_publisher(SurfaceTrajectories,'wash/cartesian_trajectories',qos)
        self.marker_pub=self.create_publisher(MarkerArray,'wash/markers',qos)
        self.joint_pub=self.create_publisher(JointTrajectory,'wash/joint_trajectory',qos)
        self.display_pub=self.create_publisher(DisplayTrajectory,'/display_planned_path',qos)
        self.server=ActionServer(self,Wash,'action_wash',execute_callback=self.execute,
            goal_callback=self.accept,cancel_callback=self.cancel,callback_group=self.group)

    def validate_speed_parameters(self,parameters):
        for parameter in parameters:
            if parameter.name not in ('cartesian_speed','angular_speed','velocity_scaling','acceleration_scaling'):
                continue
            value=parameter.value
            if not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
                return SetParametersResult(successful=False,reason=parameter.name+' must be finite and positive')
            if parameter.name in ('velocity_scaling','acceleration_scaling') and value>1.:
                return SetParametersResult(successful=False,reason=parameter.name+' must be <=1')
        return SetParametersResult(successful=True)

    def accept(self,request):
        with self.lock:
            if self.busy or self.unresolved or self.closing.is_set() or bool(request.trajectories_path)==bool(request.scan_directory):
                return GoalResponse.REJECT
            self.busy=True; self.stop.clear()
            return GoalResponse.ACCEPT

    def cancel(self,_goal):
        self.stop.set()
        return CancelResponse.ACCEPT

    def check(self):
        if self.stop.is_set() or self.closing.is_set():
            raise InterruptedError('Wash stopped')

    def wait(self,future,timeout,check=True):
        deadline=time.monotonic()+timeout
        while not future.done():
            if check:
                self.check()
            if time.monotonic()>deadline:
                raise TimeoutError('Wash dependency timed out')
            time.sleep(.02)
        if future.exception():
            raise future.exception()
        return future.result()

    def resolved(self,_future=None):
        if _future is not None:
            try:
                response=_future.result()
                if response is None or response.status not in (GoalStatus.STATUS_SUCCEEDED,
                        GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_CANCELED):
                    return
            except Exception as error:
                self.get_logger().error('Wash child result unconfirmed: '+str(error))
                return
        with self.lock:
            self.unresolved=False

    def cancel_late(self,future):
        try:
            handle=future.result()
            if handle is None or not handle.accepted:
                self.resolved()
                return
            result=handle.get_result_async()
            result.add_done_callback(self.resolved)
            handle.cancel_goal_async()
        except Exception as error:
            self.get_logger().error('Unconfirmed pending wash action: '+str(error))

    def call(self,kind,request,timeout,feedback=None,on_accept=None):
        client=self.action_clients[kind]
        deadline=time.monotonic()+self.config['dependency_timeout']
        while not client.wait_for_server(timeout_sec=.1):
            self.check()
            if time.monotonic()>deadline:
                raise TimeoutError(kind+' action unavailable')
        self.check()
        sent=client.send_goal_async(request,feedback_callback=feedback)
        try:
            handle=self.wait(sent,self.config['dependency_timeout'])
        except Exception:
            with self.lock:
                self.unresolved=True
            sent.add_done_callback(self.cancel_late)
            deadline=time.monotonic()+self.config['dependency_timeout']
            while self.unresolved and time.monotonic()<deadline:
                time.sleep(.02)
            if self.unresolved:
                raise RuntimeError('Could not confirm pending '+kind+' stopped; Wash is locked until its result arrives')
            raise
        if handle is None or not handle.accepted:
            raise RuntimeError(kind+' request rejected')
        future=handle.get_result_async()
        self.active=(handle,future)
        try:
            if on_accept is not None:
                on_accept()
            response=self.wait(future,timeout)
        except Exception:
            with self.lock:
                self.unresolved=True
            future.add_done_callback(self.resolved)
            try:
                handle.cancel_goal_async()
                self.wait(future,self.config['dependency_timeout'],check=False)
                self.resolved(future)
                if self.unresolved:
                    raise RuntimeError('Child action did not report a terminal result')
            except Exception as error:
                raise RuntimeError('Could not confirm '+kind+' stopped; Wash is locked until its result arrives: '+str(error))
            raise
        finally:
            self.active=None
        if response.status!=GoalStatus.STATUS_SUCCEEDED:
            details=getattr(response.result,'message','')
            if hasattr(response.result,'error_code'):
                raise MoveItActionError(kind,response.result.error_code.val)
            raise RuntimeError(kind+' failed: '+str(details or response.status))
        return response.result

    def feedback(self,goal,stage,message='',completed=0,total=0):
        goal.publish_feedback(Wash.Feedback(stage=stage,message=message,
            completed_waypoints=completed,total_waypoints=total))

    def publish_routes(self,routes,ros_paths,mesh_path,path):
        self.check()
        self.paths_pub.publish(SurfaceTrajectories(header=header_for(routes),program=routes['program'],
            mesh_path=mesh_path,trajectories_path=path,trajectories=ros_paths))
        markers=[Marker(action=Marker.DELETEALL)]
        for index,route in enumerate(routes['trajectories']):
            marker=Marker(header=header_for(routes),ns=route['pattern'],id=index,type=Marker.LINE_STRIP,action=Marker.ADD)
            marker.pose.orientation.w=1.; marker.scale.x=.012
            marker.color.r,marker.color.g,marker.color.b,marker.color.a=(.0,.8,1.,1.) if index==0 else (1.,.1,.7,1.)
            marker.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in route['positions']]
            markers.append(marker)
        self.marker_pub.publish(MarkerArray(markers=markers))

    def directory(self,request):
        if request.output_directory:
            parent=Path(request.output_directory).expanduser().resolve()
        elif request.scan_directory:
            parent=Path(request.scan_directory).expanduser().resolve()/'wash'
        else:
            source=Path(request.trajectories_path).expanduser().resolve()
            parent=source.parent/'wash'
            for candidate in source.parents:
                try:
                    if 'post_processing' in json.loads((candidate/'manifest.json').read_text()):
                        parent=candidate/'wash'; break
                except (OSError,ValueError):
                    continue
        directory=parent/('wash_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:8])
        directory.mkdir(parents=True,exist_ok=False)
        return directory

    def execute(self,goal):
        result=Wash.Result(); directory=None; context=''
        manifest=dict(status='running',execution_started=False)
        try:
            # Snapshot speed settings once; runtime changes apply to the next wash.
            for name in ('cartesian_speed','angular_speed','velocity_scaling','acceleration_scaling'):
                self.config[name]=self.get_parameter(name).value
            directory=self.directory(goal.request); result.output_directory=str(directory)
            manifest.update(config=self.config,input=message_to_ordereddict(goal.request))
            atomic_json(directory/'manifest.json',manifest)
            source=goal.request.trajectories_path
            if not source:
                self.feedback(goal,'surface_planning')
                planned=self.call('surface',PlanSurface.Goal(scan_directory=goal.request.scan_directory,
                    program=goal.request.program),self.config['planning_timeout']+10)
                if not planned.success:
                    raise RuntimeError(planned.message)
                source=planned.trajectories_path
            source=Path(source).expanduser().resolve()
            status=json.loads((source.parent/'manifest.json').read_text())
            if status.get('status')!='succeeded':
                raise ValueError('Wash requires a successful surface plan')
            plan=json.loads(source.read_text())
            if goal.request.program and goal.request.program!=plan.get('program',''):
                raise ValueError('Wash program differs from surface plan; run Planning with that program first')
            self.feedback(goal,'merging_paths')
            routes=merge_routes(plan,(self.config['robot_1_side'],self.config['robot_2_side']),
                self.config['front_endpoint'],self.config['point_spacing'],self.config['angular_spacing'],
                self.config['endpoint_tolerance'],self.config['max_waypoints'],self.check,
                self.config['tcp_rotation_rpy'],tcp_y_tangent=self.config['tcp_y_tangent'])
            atomic_json(directory/'cartesian_routes.json',routes)
            result.merged_paths_path=str(directory/'cartesian_routes.json')
            manifest.update(source_plan=str(source),merged_paths_path=result.merged_paths_path,
                            cartesian_waypoints=routes['waypoint_count'],
                            tcp_y_tangent=routes['tcp_y_tangent'])
            ros_paths=paths_for(routes,self.check)
            self.publish_routes(routes,ros_paths,status.get('input',{}).get('mesh_path',''),result.merged_paths_path)
            atomic_json(directory/'cartesian_routes_nominal.json',routes)
            ranges=pass_ranges(routes,self.config['allow_reposition_between_passes'])
            angles=[[0.]*routes['waypoint_count'] for _ in range(2)]
            trajectory=None; display_start=None; passes=[]
            manifest.update(ik_candidates=0,passes=passes,surface_waypoints=sum(end-start+1 for start,end in ranges),
                transition_mode='joint_space' if self.config['allow_reposition_between_passes'] else 'fixed_tcp')
            for index,(start,end) in enumerate(ranges):
                self.check(); label='Pass %d/%d'%(index+1,len(ranges)); context=label
                def progress(message,label=label):
                    fb=message.feedback
                    self.feedback(goal,fb.stage,label+': '+fb.message,fb.completed_waypoints,fb.total_waypoints)
                paths=[copy.deepcopy(path.path) for path in ros_paths]
                for path in paths: path.poses=path.poses[start:end+1]
                built=self.call('joints',BuildWashTrajectory.Goal(robot_1_path=paths[0],robot_2_path=paths[1],
                    lock_orientation=self.config['tcp_y_tangent']),
                    self.config['planning_timeout']+10,progress)
                if not built.success:
                    raise RuntimeError(built.message)
                for robot,values in enumerate((built.robot_1_axial_rotations,built.robot_2_axial_rotations)):
                    if len(values)!=end-start+1 or not all(math.isfinite(x) for x in values):
                        raise ValueError('invalid native tool rotations')
                    if self.config['tcp_y_tangent'] and any(abs(math.atan2(math.sin(x),math.cos(x)))>1e-8 for x in values):
                        raise ValueError('native IK changed locked TCP tangent orientation')
                    angles[robot][start:end+1]=values
                (directory/('pass_%d.cdr'%(index+1))).write_bytes(serialize_message(built.trajectory))
                self.feedback(goal,'planning_approach' if index==0 else 'planning_transfer',label)
                request=MoveGroup.Goal()
                request.request.group_name=self.config['combined_group']; request.request.start_state.is_diff=True
                if trajectory is not None:
                    previous=trajectory.joint_trajectory
                    request.request.start_state=RobotState(is_diff=True,joint_state=JointState(
                        name=previous.joint_names,position=previous.points[-1].positions))
                request.request.allowed_planning_time=self.config['approach_planning_time']
                request.request.num_planning_attempts=self.config['approach_planning_attempts']
                request.request.max_velocity_scaling_factor=self.config['velocity_scaling']
                request.request.max_acceleration_scaling_factor=self.config['acceleration_scaling']
                names=built.trajectory.joint_trajectory.joint_names
                first=built.trajectory.joint_trajectory.points[0].positions
                constraint=Constraints(name='wash_pass_%d_start'%(index+1))
                constraint.joint_constraints=[JointConstraint(joint_name=name,position=float(position),
                    tolerance_above=.001,tolerance_below=.001,weight=1.) for name,position in zip(names,first)]
                request.request.goal_constraints=[constraint]; request.planning_options.plan_only=True
                request.planning_options.planning_scene_diff.is_diff=True
                request.planning_options.planning_scene_diff.robot_state.is_diff=True
                for attempt in range(self.config['transfer_planning_retries']):
                    try:
                        approach=self.call('approach',request,self.config['approach_planning_time']+self.config['dependency_timeout'])
                        if approach.error_code.val!=MoveItErrorCodes.SUCCESS:
                            raise MoveItActionError('approach',approach.error_code.val)
                        break
                    except MoveItActionError as error:
                        self.check()
                        retry_codes=(MoveItErrorCodes.FAILURE,MoveItErrorCodes.PLANNING_FAILED,
                            MoveItErrorCodes.INVALID_MOTION_PLAN,MoveItErrorCodes.TIMED_OUT)
                        if self.unresolved or error.code not in retry_codes or attempt+1==self.config['transfer_planning_retries']:
                            raise
                        self.feedback(goal,'replanning_transfer',label+': '+str(error))
                (directory/('transfer_%d.cdr'%(index+1))).write_bytes(serialize_message(approach.planned_trajectory))
                if trajectory is None:
                    trajectory=combine(approach.planned_trajectory,built.trajectory)
                    display_start=approach.trajectory_start
                else:
                    if len(approach.planned_trajectory.joint_trajectory.points)>1:
                        trajectory=combine(trajectory,approach.planned_trajectory)
                    trajectory=combine(trajectory,built.trajectory)
                manifest['ik_candidates']+=built.ik_candidates
                passes.append(dict(index=index+1,start=start,end=end,ik_candidates=built.ik_candidates))
                atomic_json(directory/'manifest.json',manifest)
            context=''
            routes=apply_axial_rotations(routes,angles,self.config['tcp_rotation_rpy'])
            if self.config['allow_reposition_between_passes']:
                routes['transition_mode']='joint_space'
                for path in routes['trajectories']:
                    for phase in path['phases']:
                        if phase['kind']=='turn':
                            phase['kind']='reposition'; phase['cartesian_poses_are_reference_only']=True
            atomic_json(directory/'cartesian_routes.json',routes)
            ros_paths=paths_for(routes,self.check)
            self.publish_routes(routes,ros_paths,status.get('input',{}).get('mesh_path',''),result.merged_paths_path)
            self.feedback(goal,'retiming','TCP target %.3f m/s'%self.config['cartesian_speed'])
            deadline=time.monotonic()+self.config['dependency_timeout']
            while not self.retime_client.wait_for_service(timeout_sec=.1):
                self.check()
                if time.monotonic()>deadline: raise TimeoutError('Trajectory retiming service unavailable')
            self.check()
            timed=self.wait(self.retime_client.call_async(RetimeTrajectory.Request(trajectory=trajectory,
                cartesian_speed=self.config['cartesian_speed'],angular_speed=self.config['angular_speed'],
                velocity_scaling=self.config['velocity_scaling'],acceleration_scaling=self.config['acceleration_scaling'])),
                self.config['planning_timeout'])
            self.check()
            if not timed.success: raise RuntimeError('Trajectory retiming failed: '+timed.message)
            trajectory=timed.trajectory
            manifest['timing']=dict(cartesian_speed=self.config['cartesian_speed'],angular_speed=self.config['angular_speed'],
                max_cartesian_speed=timed.max_cartesian_speed,max_angular_speed=timed.max_angular_speed)
            result.duration=seconds(trajectory.joint_trajectory.points[-1].time_from_start)
            result.waypoint_count=len(trajectory.joint_trajectory.points)
            if result.duration>self.config['execution_timeout']:
                raise RuntimeError('Planned wash duration exceeds execution_timeout')
            result.joint_trajectory_path=str(directory/'joint_trajectory.json')
            atomic_json(directory/'joint_trajectory.json',message_to_ordereddict(trajectory))
            (directory/'joint_trajectory.cdr').write_bytes(serialize_message(trajectory))
            self.check()
            self.joint_pub.publish(trajectory.joint_trajectory)
            self.display_pub.publish(DisplayTrajectory(trajectory_start=display_start,trajectory=[trajectory]))
            self.check(); self.feedback(goal,'executing','Both robots: approach, then bottom-to-top wash',total=result.waypoint_count)
            manifest.update(execution_requested=True,source_plan=str(source),waypoint_count=result.waypoint_count,duration=result.duration)
            atomic_json(directory/'manifest.json',manifest)
            def execution_accepted():
                manifest['execution_started']=True
                atomic_json(directory/'manifest.json',manifest)
            executed=self.call('execute',ExecuteTrajectory.Goal(trajectory=trajectory,
                controller_names=self.config['controller_names']),self.config['execution_timeout'],
                on_accept=execution_accepted)
            if executed.error_code.val!=MoveItErrorCodes.SUCCESS:
                raise RuntimeError('Wash execution failed, MoveIt error '+str(executed.error_code.val))
            self.check(); result.success=True; result.message='Both robots completed bottom-to-top wash'
            manifest.update(status='succeeded',message=result.message)
            self.feedback(goal,'complete',completed=result.waypoint_count,total=result.waypoint_count)
            goal.succeed()
        except Exception as error:
            result.success=False; result.message=(context+': ' if context else '')+str(error)
            canceled=isinstance(error,InterruptedError) and goal.is_cancel_requested and not self.unresolved
            manifest.update(status='canceled' if canceled else 'failed',message=result.message,motion_unresolved=self.unresolved)
            goal.canceled() if canceled else goal.abort()
        finally:
            try:
                if directory is not None:
                    atomic_json(directory/'manifest.json',manifest)
            finally:
                with self.lock:
                    self.busy=False
        return result


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=WashServer(); shutdown=threading.Event(); shutdown_at=[0.]
    def stop(_signal,_frame):
        shutdown.set(); node.closing.set(); node.stop.set()
        shutdown_at[0]=shutdown_at[0] or time.monotonic()
    signal.signal(signal.SIGINT,stop); signal.signal(signal.SIGTERM,stop)
    executor=MultiThreadedExecutor(num_threads=6); executor.add_node(node)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=.1)
            if shutdown.is_set() and not node.busy:
                if not node.unresolved or time.monotonic()-shutdown_at[0]>30:
                    break
    finally:
        node.stop.set(); executor.shutdown(); node.server.destroy()
        for client in node.action_clients.values():
            client.destroy()
        node.retime_client.destroy(); node.destroy_node(); rclpy.shutdown()

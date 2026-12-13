"""Complete wash through real MoveIt planning/execution and a controlled JTC action."""
import os
import json
from pathlib import Path
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
import numpy as np
import yaml
import rclpy
from moveit_msgs.srv import ApplyPlanningScene
from octomap_msgs.msg import Octomap
from rclpy.serialization import deserialize_message
from rclpy.action import ActionClient,ActionServer,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers,SwitchController
from controller_manager_msgs.msg import ControllerState
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from scipy.spatial.transform import Rotation
from preentend_wash.action import Wash
from preentend_wash.node import WashServer
from native_fixture import fk,wait


class Controller(Node):
    def __init__(self,joints):
        super().__init__('wash_test_controller')
        self.joints=joints.copy(); self.requests=[]; self.active=False; self.switches=[]
        self.list_service=self.create_service(ListControllers,'/controller_manager/list_controllers',self.list_controllers,callback_group=ReentrantCallbackGroup())
        self.switch_service=self.create_service(SwitchController,'/controller_manager/switch_controller',self.switch_controllers,callback_group=ReentrantCallbackGroup())
        self.pub=self.create_publisher(JointState,'/joint_states',10)
        self.timer=self.create_timer(.02,self.publish)
        self.server=ActionServer(self,FollowJointTrajectory,'/preentend_controller/follow_joint_trajectory',
            self.execute,cancel_callback=lambda _goal:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
    def list_controllers(self,request,response):
        interfaces=[name+'/position' for name in self.joints]
        response.controller=[ControllerState(name='preentend_controller',
            type='joint_trajectory_controller/JointTrajectoryController',
            state='active' if self.active else 'inactive',required_command_interfaces=interfaces,
            claimed_interfaces=interfaces if self.active else [])]
        return response
    def switch_controllers(self,request,response):
        self.switches.append(request)
        if 'preentend_controller' in request.deactivate_controllers: self.active=False
        if 'preentend_controller' in request.activate_controllers: self.active=True
        response.ok=True; return response
    def publish(self):
        self.pub.publish(JointState(header=self.header(),name=list(self.joints),position=list(self.joints.values()),velocity=[0.]*len(self.joints)))
    def header(self):
        from std_msgs.msg import Header
        return Header(stamp=self.get_clock().now().to_msg())
    def execute(self,goal):
        if not self.active:
            goal.abort()
            return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.INVALID_GOAL,error_string='Controller is inactive')
        self.requests.append(goal.request.trajectory)
        self.joints.update(zip(goal.request.trajectory.joint_names,goal.request.trajectory.points[-1].positions))
        self.publish(); time.sleep(.1)
        result=FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)
        goal.succeed(); return result


def test_real_moveit_approach_and_single_coordinated_execution(tmp_path):
    saved=os.environ.get('PREENTEND_WASH_SAVED_PLAN','')
    if int(os.environ.get('ROS_DOMAIN_ID','0'))<100:
        raise ValueError('MoveIt validation must use an isolated ROS_DOMAIN_ID >=100')
    share=Path(get_package_share_directory('preentend_moveit_config'))
    model=(MoveItConfigsBuilder('preentend_urdf',package_name='preentend_moveit_config')
        .robot_description(file_path='config/preentend.urdf.xacro',mappings={
            'controllers_file':str(share/'config/ros2_controllers.yaml'),
            'initial_positions_file':str(share/'config/initial_positions.yaml')})
        .robot_description_semantic(file_path='config/preentend.srdf')
        .joint_limits(file_path='config/joint_limits.yaml').planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    scan=yaml.safe_load((Path(get_package_share_directory('preentend_perception'))/'config/scan.yaml').read_text())
    joints=dict(zip(scan['joint_names'],scan['targets'][0]['positions']))
    parameters=model.to_dict(); parameters.update({
        'require_vehicle_octomap':False,'track_seed_follow_tcp':False,'planning_timeout':30.,
        'allow_axial_rotation':False,'tcp_rotation_rpy':[0.,0.,0.],
        'moveit_controller_manager':'moveit_ros_control_interface/Ros2ControlManager',
        'moveit_manage_controllers':True,'allow_trajectory_execution':True})
    if saved:
        parameters.update({'require_vehicle_octomap':True,'track_seed_follow_tcp':True,
            'planning_timeout':300.,'allow_axial_rotation':True,'tcp_rotation_rpy':[0.,-np.pi/2,0.]})
    config=tmp_path/'parameters.yaml'; config.write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
    transforms=fk(parameters['robot_description'],joints)
    plan=dict(frame_id='world',stamp={'sec':1,'nanosec':0},program='test',pattern_boxes=[],trajectories=[])
    for robot,side in [(1,'left'),(2,'right')]:
        transform=transforms['robot_%d_eef_tcp'%robot]
        for role,angle,twist in [('end',np.pi/2,.01),('hidden',np.pi/4,.02),('start',0.,.03)]:
            name=side+'_'+role; p=transform[:3,3]
            q=(Rotation.from_matrix(transform[:3,:3])*Rotation.from_euler('x',twist)).as_quat()
            plan['pattern_boxes'].append(dict(name=name,family='mirrored_longitudinal',side=side,angle_from_ground=angle))
            plan['trajectories'].append(dict(pattern=name,stroke_index=0,segment_index=0,
                positions=[p.tolist(),(p+[.003,0.,0.]).tolist()],orientations_xyzw=[q.tolist(),q.tolist()]))
    if saved: plan=json.loads(Path(saved).read_text())
    source=tmp_path/'plan/trajectories.json'; source.parent.mkdir()
    source.write_text(json.dumps(plan)); (source.parent/'manifest.json').write_text(json.dumps({'status':'succeeded'}))
    rclpy.init(); controller=Controller(joints); wash=WashServer()
    if not saved:
        wash.config['tcp_rotation_rpy']=[0.,0.,0.]
        wash.config['tcp_y_tangent']=False
    client=ActionClient(controller,Wash,'action_wash')
    executor=MultiThreadedExecutor(num_threads=8)
    executor.add_node(controller); executor.add_node(wash)
    thread=threading.Thread(target=executor.spin,daemon=True); thread.start()
    processes=[]; logs=[]
    try:
        for package,executable in [('moveit_ros_move_group','move_group'),('preentend_wash','action_build_wash_trajectory')]:
            log=(tmp_path/(executable+'.log')).open('w'); logs.append(log)
            binary=Path(get_package_prefix(package))/'lib'/package/executable
            arguments=[str(binary),'--ros-args']
            if package=='preentend_wash':
                arguments+=['--params-file',str(Path(get_package_share_directory('preentend_wash'))/'config/wash.yaml')]
            arguments+=['--params-file',str(config)]
            processes.append(subprocess.Popen(arguments,stdout=log,stderr=log))
        assert client.wait_for_server(timeout_sec=15)
        for dependency in ('joints','approach','execute'):
            assert wash.action_clients[dependency].wait_for_server(timeout_sec=20),dependency
        time.sleep(1.)
        if saved:
            scene_client=controller.create_client(ApplyPlanningScene,'/apply_planning_scene')
            assert scene_client.wait_for_service(timeout_sec=15)
            request=ApplyPlanningScene.Request(); request.scene.is_diff=True; request.scene.robot_state.is_diff=True
            cloud=deserialize_message(Path(os.environ['PREENTEND_WASH_SAVED_OCTOMAP']).read_bytes(),Octomap)
            request.scene.world.octomap.header=cloud.header
            request.scene.world.octomap.origin.orientation.w=1.; request.scene.world.octomap.octomap=cloud
            assert wait(scene_client.call_async(request)).success
            controller.destroy_client(scene_client)
        def progress(message):
            if saved:
                value=message.feedback
                if (value.completed_waypoints-1)%100==0 or value.stage not in ('inverse_kinematics',):
                    print(value.stage,value.message,value.completed_waypoints,flush=True)
        handle=wait(client.send_goal_async(Wash.Goal(trajectories_path=str(source)),feedback_callback=progress))
        assert handle.accepted
        response=wait(handle.get_result_async(),timeout=900 if saved else 60)
        assert response.status==GoalStatus.STATUS_SUCCEEDED,response.result.message
        assert response.result.success and len(controller.requests)==1
        assert controller.active and controller.switches
        assert any('preentend_controller' in request.activate_controllers for request in controller.switches)
        assert len(controller.requests[0].joint_names)==14
        assert Path(response.result.joint_trajectory_path).is_file()
        manifest=json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
        assert manifest['status']=='succeeded' and manifest['execution_started']
        if saved: print('SAVED_PLAN_VALIDATED',response.result.output_directory,response.result.waypoint_count,response.result.duration,flush=True)
    finally:
        wash.stop.set()
        for process in processes:
            if process.poll() is None: process.send_signal(signal.SIGINT)
        for process in processes:
            try: process.wait(timeout=10)
            except subprocess.TimeoutExpired: process.kill(); process.wait()
        executor.shutdown(); thread.join(timeout=3)
        client.destroy(); controller.server.destroy(); wash.server.destroy()
        for child in wash.action_clients.values(): child.destroy()
        controller.destroy_node(); wash.destroy_node(); rclpy.shutdown()
        for log in logs: log.close()

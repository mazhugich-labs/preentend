"""Read-only native MoveIt builder harness; never creates an execution controller."""
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import deserialize_message,serialize_message
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.msg import PlanningScene,AllowedCollisionEntry
from sensor_msgs.msg import JointState
from octomap_msgs.msg import Octomap
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from preentend_wash.action import BuildWashTrajectory
from preentend_wash.routes import merge_routes
from preentend_planner.ros_io import paths_for


def wait(future,timeout=330):
    deadline=time.monotonic()+timeout
    while not future.done() and time.monotonic()<deadline: time.sleep(.02)
    if not future.done(): raise TimeoutError('Native wash harness timed out')
    return future.result()


def fk(urdf,positions):
    root=ET.fromstring(urdf)
    transforms={'world':np.eye(4)}
    joints=list(root.findall('joint'))
    while joints:
        progress=False
        for joint in list(joints):
            parent=joint.find('parent').get('link'); child=joint.find('child').get('link')
            if parent not in transforms: continue
            origin=joint.find('origin'); transform=np.eye(4)
            if origin is not None:
                transform[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
                transform[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
            motion=np.eye(4); value=positions.get(joint.get('name'),0.)
            if joint.get('type') in ('revolute','continuous','prismatic'):
                axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ')
                if joint.get('type')=='prismatic': motion[:3,3]=axis*value
                else: motion[:3,:3]=Rotation.from_rotvec(axis*value).as_matrix()
            transforms[child]=transforms[parent]@transform@motion
            joints.remove(joint); progress=True
        if not progress: raise ValueError('URDF FK root or topology invalid')
    return transforms


class NativeHarness:
    def __init__(self,directory,octomap_path=None,extra=None):
        if int(os.environ.get('ROS_DOMAIN_ID','0'))<100:
            raise ValueError('Native wash validation requires an isolated ROS_DOMAIN_ID >=100')
        self.directory=Path(directory); self.directory.mkdir(parents=True,exist_ok=True)
        share=get_package_share_directory('preentend_moveit_config')
        model=(MoveItConfigsBuilder('preentend_urdf',package_name='preentend_moveit_config')
            .robot_description(file_path='config/preentend.urdf.xacro',mappings={
                'controllers_file':str(Path(share)/'config/ros2_controllers.yaml'),
                'initial_positions_file':str(Path(share)/'config/initial_positions.yaml')})
            .robot_description_semantic(file_path='config/preentend.srdf')
            .joint_limits(file_path='config/joint_limits.yaml').to_moveit_configs())
        parameters=model.to_dict(); parameters['require_vehicle_octomap']=bool(octomap_path)
        parameters['track_seed_follow_tcp']=False
        parameters.update(extra or {})
        self.process_parameters=parameters
        parameter_file=self.directory/'parameters.yaml'
        parameter_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':parameters}}))
        rclpy.init()
        self.node=Node('native_wash_harness')
        scan=yaml.safe_load((Path(get_package_share_directory('preentend_perception'))/'config/scan.yaml').read_text())
        self.joints=dict(zip(scan['joint_names'],scan['targets'][0]['positions']))
        self.transforms=fk(parameters['robot_description'],self.joints)
        self.scene=PlanningScene(); self.scene.robot_model_name=ET.fromstring(parameters['robot_description']).get('name')
        self.scene.robot_state.joint_state=JointState(name=list(self.joints),position=list(self.joints.values()))
        names=[link.get('name') for link in ET.fromstring(parameters['robot_description']).findall('link')]
        allowed=np.eye(len(names),dtype=bool)
        for pair in ET.fromstring(parameters['robot_description_semantic']).findall('disable_collisions'):
            a,b=names.index(pair.get('link1')),names.index(pair.get('link2'))
            allowed[a,b]=allowed[b,a]=True
        self.scene.allowed_collision_matrix.entry_names=names
        self.scene.allowed_collision_matrix.entry_values=[AllowedCollisionEntry(enabled=row.tolist()) for row in allowed]
        if octomap_path:
            cloud=deserialize_message(Path(octomap_path).read_bytes(),Octomap)
            self.scene.world.octomap.header=cloud.header
            self.scene.world.octomap.origin.orientation.w=1.
            self.scene.world.octomap.octomap=cloud
        self.service=self.node.create_service(GetPlanningScene,'/get_planning_scene',self.respond)
        self.client=ActionClient(self.node,BuildWashTrajectory,'build_wash_trajectory')
        self.executor=MultiThreadedExecutor(num_threads=3); self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True); self.thread.start()
        self.log=(self.directory/'native.log').open('w')
        executable=Path(get_package_prefix('preentend_wash'))/'lib/preentend_wash/action_build_wash_trajectory'
        config=Path(get_package_share_directory('preentend_wash'))/'config/wash.yaml'
        self.process=subprocess.Popen([str(executable),'--ros-args','--params-file',str(config),
            '--params-file',str(parameter_file)],stdout=self.log,stderr=self.log)
        if not self.client.wait_for_server(timeout_sec=20):
            self.close(); raise RuntimeError('Native builder did not start; see '+str(self.directory/'native.log'))

    def respond(self,request,response):
        self.scene.robot_state.joint_state.header.stamp=self.node.get_clock().now().to_msg()
        response.scene=self.scene
        return response

    def tiny_paths(self,count=3):
        paths=[]
        for i in (1,2):
            matrix=self.transforms['robot_%d_eef_tcp'%i]
            path=RosPath(); path.header.frame_id='world'
            for step in np.linspace(0.,.003,count):
                pose=PoseStamped(); pose.header=path.header
                pose.pose.position.x=float(matrix[0,3]+step); pose.pose.position.y=float(matrix[1,3]); pose.pose.position.z=float(matrix[2,3])
                q=Rotation.from_matrix(matrix[:3,:3]).as_quat()
                pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,q)
                path.poses.append(pose)
            paths.append(path)
        return paths

    def close(self):
        if hasattr(self,'process') and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try: self.process.wait(timeout=10)
            except subprocess.TimeoutExpired: self.process.kill(); self.process.wait()
        if hasattr(self,'executor'): self.executor.shutdown(); self.thread.join(timeout=3)
        if hasattr(self,'client'): self.client.destroy()
        if hasattr(self,'node'): self.node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        if hasattr(self,'log'): self.log.close()


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(); parser.add_argument('--plan',required=True); parser.add_argument('--octomap',required=True)
    parser.add_argument('--directory',default='/tmp/native-wash-check'); parser.add_argument('--yaw',type=float,default=0.)
    parser.add_argument('--pitch',type=float,default=0.)
    parser.add_argument('--start',type=int,default=0); parser.add_argument('--count',type=int)
    parser.add_argument('--reverse',action='store_true')
    args=parser.parse_args()
    harness=NativeHarness(args.directory,args.octomap,{'track_seed_follow_tcp':True})
    try:
        plan=json.loads(Path(args.plan).read_text()); routes=merge_routes(plan)
        if args.yaw or args.pitch:
            for path in routes['trajectories']:
                path['orientations_xyzw']=(Rotation.from_quat(path['orientations_xyzw'])*Rotation.from_euler('xyz',[0.,args.pitch,args.yaw])).as_quat().tolist()
        for path in routes['trajectories']:
            stop=args.start+args.count if args.count is not None else None
            for key in ('positions','orientations_xyzw'):
                path[key]=path[key][args.start:stop]
                if args.reverse: path[key].reverse()
        paths=paths_for(routes)
        def feedback(message):
            value=message.feedback
            if value.message.startswith('debug') or (value.completed_waypoints-1)%100==0 or value.stage=='replanning':
                print(json.dumps({'stage':value.stage,'waypoint':value.completed_waypoints,'message':value.message}),flush=True)
        handle=wait(harness.client.send_goal_async(BuildWashTrajectory.Goal(robot_1_path=paths[0].path,robot_2_path=paths[1].path),feedback_callback=feedback))
        response=wait(handle.get_result_async())
        if response.result.success:
            (harness.directory/'trajectory.cdr').write_bytes(serialize_message(response.result.trajectory))
            (harness.directory/'first_state.cdr').write_bytes(serialize_message(response.result.first_state))
            (harness.directory/'axial_rotations.json').write_text(json.dumps([
                list(response.result.robot_1_axial_rotations),list(response.result.robot_2_axial_rotations)]))
        print(json.dumps({'status':response.status,'success':response.result.success,'message':response.result.message,
                         'joint_waypoints':len(response.result.trajectory.joint_trajectory.points),
                         'ik_candidates':response.result.ik_candidates}))
    finally: harness.close()

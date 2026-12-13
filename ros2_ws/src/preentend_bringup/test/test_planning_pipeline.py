"""Panel action client -> real planner worker -> retained paths and RViz markers."""
import json
from pathlib import Path
import queue
import signal
import subprocess
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix
import open3d as o3d
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from visualization_msgs.msg import MarkerArray
import yaml
import numpy as np
from scipy.spatial.transform import Rotation
from preentend_bringup.programs import ProgramClient
from preentend_planner.msg import SurfaceTrajectories


def test_panel_planning_runs_real_pipeline_and_publishes_all_segments():
    with tempfile.TemporaryDirectory() as temporary:
        root=Path(temporary)
        scan=root/'scan_completed'
        processing=scan/'processing/run'
        processing.mkdir(parents=True)
        mesh=processing/'surface.ply'
        o3d.io.write_triangle_mesh(str(mesh),o3d.geometry.TriangleMesh.create_box(4.,2.,1.).translate([-2.,-1.,-.5]))
        (processing/'manifest.json').write_text(json.dumps({'frame_id':'world','stamp':{'sec':42,'nanosec':0}}))
        (scan/'manifest.json').write_text(json.dumps({'status':'succeeded','post_processing':{
            'status':'succeeded','mesh_path':str(mesh)}}))
        config=root/'programs.yaml'
        config.write_text(yaml.safe_dump({'version':1,'bbox':{'method':'axis_aligned'},
            'tool':{'normal_constraint':'ray_plane'},
            'postprocessing':{'plugin':'preentend_planner.postprocessing:PlanarEnvelope'},
            'shared_endpoints':{'method':'mesh_section','extension':.6,'clearance':.1},
            'path_family':{'plugin':'preentend_planner.families:MirroredLongitudinal',
                'parameters':{'ground_plane_z':-.5,'endpoints':{
                    'mid_plane_offset':.6,'ground_plane_offset':.7}}},
            'program':'quick_rinse','programs':{'quick_rinse':{'hidden_paths':1}}}))
        executable=Path(get_package_prefix('preentend_planner'))/'lib/preentend_planner/action_plan_surface'
        with (root/'planner.log').open('w+') as log:
            process=subprocess.Popen([str(executable),'--ros-args','-r','__ns:=/pipeline_test',
                '-p','config_file:='+str(config)],stdout=log,stderr=log)
            rclpy.init()
            events=queue.Queue()
            client=ProgramClient(events,'/pipeline_test/no_scan','/pipeline_test/action_plan_surface',str(root))
            executor=MultiThreadedExecutor(num_threads=3)
            executor.add_node(client)
            spin=threading.Thread(target=executor.spin,daemon=True)
            spin.start()
            subscriptions=[]
            try:
                assert client.action_clients['Planning'].wait_for_server(timeout_sec=15)
                assert client.select('Planning')
                assert client.ready
                client.start()
                completion=None
                deadline=time.monotonic()+20
                while time.monotonic()<deadline:
                    try:
                        _kind,value=events.get(timeout=.1)
                    except queue.Empty:
                        continue
                    if value['state']=='idle' and value['message'].startswith('Planning complete:'):
                        completion=value
                        break
                    if value['message'].startswith('Planning failed:'):
                        raise AssertionError(value['message'])
                assert completion is not None,client.message
                # Connect only after completion: both full paths and preview must be retained.
                plans,previews=[],[]
                qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
                subscriptions=[client.create_subscription(SurfaceTrajectories,'/pipeline_test/surface_plan/trajectories',plans.append,qos),
                               client.create_subscription(MarkerArray,'/pipeline_test/surface_plan/markers',previews.append,qos)]
                deadline=time.monotonic()+5
                while (not plans or not previews) and time.monotonic()<deadline:
                    time.sleep(.02)
                assert plans and previews
                published=plans[-1]
                assert published.program=='quick_rinse'
                assert published.header.frame_id=='world'
                assert published.header.stamp.sec==42
                assert published.mesh_path==str(mesh)
                assert Path(published.trajectories_path).is_relative_to(scan/'trajectories')
                output=json.loads(Path(published.trajectories_path).read_text())
                assert output['raw_trajectories']
                assert all(p['postprocessed'] for p in output['trajectories'])
                assert all(p['endpoint_sections'] for p in output['trajectories'])
                assert (Path(published.trajectories_path).parent/'endpoint_surface_paths.ply').is_file()
                assert len(published.trajectories)==len(output['trajectories'])
                assert {p.pattern for p in published.trajectories}=={
                    'left_start','left_hidden_1','left_end','right_start','right_hidden_1','right_end'}
                strips=[m for m in previews[-1].markers if m.type==m.LINE_STRIP]
                assert len(strips)==len(published.trajectories)
                assert [len(m.points) for m in strips]==[len(p.path.poses) for p in published.trajectories]
                assert all(len(p.path.poses)>=2 for p in published.trajectories)
                boxes={b['name']:b for b in output['pattern_boxes']}
                for path in output['trajectories']:
                    frame=boxes[path['pattern']]['drawing_frame']
                    plane_normal=Rotation.from_quat(frame['orientation_xyzw']).as_matrix()[:,1]
                    assert np.allclose((np.asarray(path['positions'])-frame['position'])@plane_normal,0.,atol=1e-6)
                published_by_name={p.pattern:p for p in published.trajectories}
                for path in output['trajectories']:
                    side=boxes[path['pattern']]['side']
                    endpoints=output['shared_endpoints']['sides'][side]
                    assert path['positions'][0]==endpoints['start']
                    assert path['positions'][-1]==endpoints['end']
                    poses=published_by_name[path['pattern']].path.poses
                    for pose,point in [(poses[0],endpoints['start']),(poses[-1],endpoints['end'])]:
                        position=pose.pose.position
                        assert [position.x,position.y,position.z]==point
            finally:
                client.stop()
                process.send_signal(signal.SIGINT)
                process.wait(timeout=8)
                executor.shutdown()
                spin.join(timeout=3)
                for subscription in subscriptions:
                    client.destroy_subscription(subscription)
                client.destroy_clients()
                client.destroy_node()
                rclpy.shutdown()

"""Real ROS wash orchestration with controlled planning and execution actions."""
import json
import threading
import time
from pathlib import Path
import pytest
import rclpy
from rclpy.action import ActionClient,ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup,ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes
from preentend_planner.action import PlanSurface
from preentend_planner.msg import SurfaceTrajectories
from preentend_wash.action import Wash,BuildWashTrajectory
from preentend_wash.srv import RetimeTrajectory
from preentend_wash.node import WashServer
from test_routes import plan,trajectory


class Dependencies(Node):
    def __init__(self,source):
        super().__init__('wash_test_dependencies')
        self.source=source; self.mode='success'; self.calls=[]; self.canceled=[]; self.axial=(0.,0.)
        self.accepting=threading.Event()
        group=ReentrantCallbackGroup()
        self.retime=self.create_service(RetimeTrajectory,'retime_wash_trajectory',self.retime_trajectory,callback_group=group)
        self.servers=[]
        for kind,action,name in [('surface',PlanSurface,'/action_plan_surface'),
                ('joints',BuildWashTrajectory,'build_wash_trajectory'),('approach',MoveGroup,'/move_action'),
                ('execute',ExecuteTrajectory,'/execute_trajectory')]:
            self.servers.append(ActionServer(self,action,name,
                execute_callback=lambda goal,kind=kind:self.execute(kind,goal),
                goal_callback=lambda request,kind=kind:self.accept(kind,request),
                cancel_callback=lambda goal,kind=kind:self.cancel(kind,goal),callback_group=group))
    def retime_trajectory(self,request,response):
        self.calls.append(('retime',request))
        response.success=self.mode!='fail_retime'; response.message='injected retime failure' if not response.success else 'OK'
        response.trajectory=request.trajectory
        return response
    def accept(self,kind,request):
        if self.mode=='slow_accept' and kind=='joints':
            self.accepting.set(); time.sleep(.3)
        return GoalResponse.ACCEPT
    def cancel(self,kind,goal):
        self.canceled.append(kind)
        return CancelResponse.ACCEPT
    def execute(self,kind,goal):
        self.calls.append((kind,goal.request))
        result={'surface':PlanSurface.Result,'joints':BuildWashTrajectory.Result,
                'approach':MoveGroup.Result,'execute':ExecuteTrajectory.Result}[kind]()
        if (self.mode=='hold_'+kind) or (self.mode=='slow_accept' and kind=='joints'):
            deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                if goal.is_cancel_requested:
                    goal.canceled(); return result
                time.sleep(.01)
        if self.mode=='fail_'+kind:
            if kind in ('surface','joints'): result.message='injected '+kind+' failure'
            else: result.error_code.val=MoveItErrorCodes.PLANNING_FAILED
            goal.abort(); return result
        if kind=='surface': result.success=True; result.trajectories_path=str(self.source)
        if kind=='joints':
            result.success=True; result.trajectory=trajectory(['a','b'],[[1,2],[1,2] if self.mode=='stationary' else [2,3]],[0,1])
            result.robot_1_axial_rotations=[self.axial[0]]*len(goal.request.robot_1_path.poses)
            result.robot_2_axial_rotations=[self.axial[1]]*len(goal.request.robot_2_path.poses)
        if kind=='approach':
            assert goal.request.planning_options.plan_only
            result.error_code.val=MoveItErrorCodes.SUCCESS
            start=goal.request.request.start_state.joint_state.position
            result.planned_trajectory=(trajectory(['a','b'],[[1,2]],[0]) if start and self.mode=='stationary' else
                trajectory(['a','b'],[list(start) if start else [0,0],[1,2]],[0,1]))
        if kind=='execute': result.error_code.val=MoveItErrorCodes.SUCCESS
        goal.succeed(); return result


@pytest.fixture
def harness(tmp_path):
    source=tmp_path/'plan/trajectories.json'; source.parent.mkdir()
    source.write_text(json.dumps(plan()))
    (source.parent/'manifest.json').write_text(json.dumps({'status':'succeeded'}))
    rclpy.init()
    server=WashServer(); server.config['tcp_y_tangent']=False; server.config['allow_reposition_between_passes']=False; dependencies=Dependencies(source); client_node=Node('wash_test_client')
    client=ActionClient(client_node,Wash,'action_wash')
    executor=MultiThreadedExecutor(num_threads=8)
    for node in (server,dependencies,client_node): executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True); thread.start()
    assert client.wait_for_server(timeout_sec=10)
    for dependency in server.action_clients.values(): assert dependency.wait_for_server(timeout_sec=10)
    yield source,server,dependencies,client,client_node
    server.stop.set(); dependencies.mode='success'
    deadline=time.monotonic()+5
    while (server.busy or server.unresolved) and time.monotonic()<deadline: time.sleep(.02)
    executor.shutdown(); thread.join(timeout=3)
    client.destroy(); server.server.destroy()
    for child in server.action_clients.values(): child.destroy()
    for action in dependencies.servers: action.destroy()
    for node in (server,dependencies,client_node): node.destroy_node()
    rclpy.shutdown()


def wait(future,timeout=10):
    deadline=time.monotonic()+timeout
    while not future.done() and time.monotonic()<deadline: time.sleep(.01)
    assert future.done()
    return future.result()


def send(harness,**kwargs):
    source,_server,_dependencies,client,_node=harness
    return wait(client.send_goal_async(Wash.Goal(trajectories_path=str(source),**kwargs)))


def test_success_executes_one_combined_trajectory_and_retains_merged_routes(harness):
    source,server,deps,client,node=harness
    handle=send(harness); response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_SUCCEEDED and response.result.success
    assert [kind for kind,_request in deps.calls]==['joints','approach','retime','execute']
    executed=deps.calls[-1][1]
    assert executed.controller_names==['/preentend_controller']
    assert len(executed.trajectory.joint_trajectory.points)==4
    directory=Path(response.result.output_directory)
    assert json.loads((directory/'manifest.json').read_text())['execution_started']
    assert json.loads(source.read_text())==plan()
    received=[]
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
    sub=node.create_subscription(SurfaceTrajectories,'wash/cartesian_trajectories',received.append,qos)
    deadline=time.monotonic()+5
    while not received and time.monotonic()<deadline: time.sleep(.02)
    assert received and len(received[0].trajectories)==2
    node.destroy_subscription(sub)


@pytest.mark.parametrize('stage',['joints','approach'])
def test_planning_failure_never_executes_motion(harness,stage):
    _source,_server,deps,_client,_node=harness; deps.mode='fail_'+stage
    response=wait(send(harness).get_result_async())
    assert response.status==GoalStatus.STATUS_ABORTED
    assert not any(kind=='execute' for kind,_request in deps.calls)


@pytest.mark.parametrize('stage',['joints','execute','slow_accept'])
def test_stop_cancels_active_or_pending_child_and_rejects_duplicate_goal(harness,stage):
    _source,server,deps,_client,_node=harness
    deps.mode=stage if stage=='slow_accept' else 'hold_'+stage
    handle=send(harness)
    if stage=='slow_accept':
        assert deps.accepting.wait(timeout=5)
    else:
        deadline=time.monotonic()+5
        while not any(kind==stage for kind,_request in deps.calls) and time.monotonic()<deadline: time.sleep(.01)
    duplicate=send(harness); assert not duplicate.accepted
    wait(handle.cancel_goal_async())
    response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_CANCELED
    expected='joints' if stage=='slow_accept' else stage
    deadline=time.monotonic()+2
    while expected not in deps.canceled and time.monotonic()<deadline: time.sleep(.01)
    assert expected in deps.canceled and not server.unresolved
    if expected=='joints': assert not any(kind=='execute' for kind,_request in deps.calls)


def test_stop_before_any_child_is_sent(harness):
    _source,server,deps,_client,_node=harness
    entered,release=threading.Event(),threading.Event()
    original=server.publish_routes
    def paused(*args):
        entered.set(); release.wait(timeout=5); original(*args)
    server.publish_routes=paused
    handle=send(harness)
    assert entered.wait(timeout=5)
    wait(handle.cancel_goal_async()); release.set()
    response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_CANCELED and not deps.calls and not server.unresolved


def test_scan_input_runs_surface_planning_first(harness,tmp_path):
    _source,_server,deps,client,_node=harness
    handle=wait(client.send_goal_async(Wash.Goal(scan_directory=str(tmp_path/'scan'))))
    response=wait(handle.get_result_async())
    assert response.status==GoalStatus.STATUS_SUCCEEDED
    assert [kind for kind,_request in deps.calls]==['surface','joints','approach','retime','execute']


def test_controller_failure_is_reported_without_execution_retry(harness):
    _source,_server,deps,_client,_node=harness; deps.mode='fail_execute'
    response=wait(send(harness).get_result_async())
    assert response.status==GoalStatus.STATUS_ABORTED and not response.result.success
    assert 'MoveIt error' in response.result.message
    assert len([kind for kind,_request in deps.calls if kind=='execute'])==1
    manifest=json.loads((Path(response.result.output_directory)/'manifest.json').read_text())
    assert manifest['execution_started'] and manifest['status']=='failed'


def test_saved_and_published_routes_use_the_native_selected_tool_roll(harness):
    import numpy as np
    from scipy.spatial.transform import Rotation
    source,server,deps,client,node=harness
    deps.axial=(.4,-.3)
    response=wait(send(harness).get_result_async())
    assert response.result.success,response.result.message
    directory=Path(response.result.output_directory)
    nominal=json.loads((directory/'cartesian_routes_nominal.json').read_text())
    actual=json.loads((directory/'cartesian_routes.json').read_text())
    axis=np.array(actual['axial_rotation_axis'])
    for first,second,angle in zip(nominal['trajectories'],actual['trajectories'],deps.axial):
        assert first['positions']==second['positions']
        relative=Rotation.from_quat(first['orientations_xyzw']).inv()*Rotation.from_quat(second['orientations_xyzw'])
        expected=Rotation.from_rotvec(angle*axis)
        assert np.max((relative.inv()*expected).magnitude())<1e-10
        assert np.allclose(second['axial_rotations'],angle)


def test_repositioning_plans_all_passes_and_transfers_before_one_execution(harness):
    source,server,deps,client,node=harness
    server.config['allow_reposition_between_passes']=True
    response=wait(send(harness).get_result_async())
    assert response.result.success,response.result.message
    assert [kind for kind,_ in deps.calls]==['joints','approach']*3+['retime','execute']
    transfers=[request for kind,request in deps.calls if kind=='approach']
    assert not transfers[0].request.start_state.joint_state.position
    for transfer in transfers[1:]:
        assert list(transfer.request.start_state.joint_state.position)==[2.,3.]
        assert transfer.planning_options.plan_only
    directory=Path(response.result.output_directory)
    actual=json.loads((directory/'cartesian_routes.json').read_text())
    assert actual['transition_mode']=='joint_space'
    manifest=json.loads((directory/'manifest.json').read_text())
    assert len(manifest['passes'])==3 and manifest['transition_mode']=='joint_space'
    assert all((directory/('pass_%d.cdr'%i)).is_file() for i in range(1,4))


def test_later_pass_failure_never_executes_an_earlier_pass(harness):
    source,server,deps,client,node=harness
    server.config['allow_reposition_between_passes']=True
    original=deps.execute
    count=[0]
    def fail_second(kind,goal):
        if kind=='joints':
            count[0]+=1
            if count[0]==2: deps.mode='fail_joints'
        return original(kind,goal)
    deps.execute=fail_second
    response=wait(send(harness).get_result_async())
    assert not response.result.success and 'Pass 2/3' in response.result.message
    assert not any(kind=='execute' for kind,_ in deps.calls)


def test_a_transfer_already_at_its_goal_does_not_require_motion(harness):
    source,server,deps,client,node=harness
    server.config['allow_reposition_between_passes']=True; deps.mode='stationary'
    response=wait(send(harness).get_result_async())
    assert response.result.success,response.result.message
    assert len([kind for kind,_ in deps.calls if kind=='execute'])==1


def test_invalid_moveit_transfer_is_replanned_before_execution(harness):
    source,server,deps,client,node=harness
    original=deps.execute; failed=[False]
    def flaky(kind,goal):
        if kind=='approach' and not failed[0]:
            failed[0]=True; deps.mode='fail_approach'
            result=original(kind,goal); deps.mode='success'
            return result
        return original(kind,goal)
    deps.execute=flaky
    response=wait(send(harness).get_result_async())
    assert response.result.success,response.result.message
    assert [kind for kind,_ in deps.calls]==['joints','approach','approach','retime','execute']


def test_absolute_speed_runtime_changes_are_forwarded_to_final_timing(harness):
    from rclpy.parameter import Parameter
    source,server,deps,client,node=harness
    assert server.set_parameters([Parameter('cartesian_speed',value=.35)])[0].successful
    assert not server.set_parameters([Parameter('cartesian_speed',value=-.1)])[0].successful
    assert not server.set_parameters([Parameter('velocity_scaling',value=1.1)])[0].successful
    result=wait(send(harness).get_result_async()).result
    assert result.success,result.message
    request=next(request for kind,request in deps.calls if kind=='retime')
    assert request.cartesian_speed==.35


def test_timing_failure_never_executes_motion(harness):
    source,server,deps,client,node=harness; deps.mode='fail_retime'
    result=wait(send(harness).get_result_async()).result
    assert not result.success and 'retiming failed' in result.message
    assert not any(kind=='execute' for kind,_ in deps.calls)


def test_runtime_speed_changes_apply_to_the_next_wash(harness):
    from rclpy.parameter import Parameter
    source,server,deps,client,node=harness
    deps.mode='hold_execute'; first=send(harness)
    deadline=time.monotonic()+5
    while not any(kind=='execute' for kind,_ in deps.calls) and time.monotonic()<deadline: time.sleep(.01)
    original=next(request.cartesian_speed for kind,request in deps.calls if kind=='retime')
    assert server.set_parameters([Parameter('cartesian_speed',value=.4)])[0].successful
    assert server.config['cartesian_speed']==original
    wait(first.cancel_goal_async()); wait(first.get_result_async())
    deps.mode='success'
    result=wait(send(harness).get_result_async()).result
    assert result.success,result.message
    assert [request.cartesian_speed for kind,request in deps.calls if kind=='retime']==[original,.4]


@pytest.mark.parametrize('bad_roll',[False,True])
def test_tangent_mode_locks_native_orientation_before_any_execution(harness,bad_roll):
    source,server,deps,client,node=harness
    server.config['tcp_y_tangent']=True
    server.config['allow_reposition_between_passes']=True
    if bad_roll: deps.axial=(.1,0.)
    response=wait(send(harness).get_result_async())
    requests=[request for kind,request in deps.calls if kind=='joints']
    assert requests and all(request.lock_orientation for request in requests)
    if bad_roll:
        assert not response.result.success
        assert 'locked TCP' in response.result.message
        assert not any(kind in ('approach','execute') for kind,_ in deps.calls)
    else:
        assert response.result.success,response.result.message
        routes=json.loads(Path(response.result.merged_paths_path).read_text())
        assert routes['tcp_y_tangent']

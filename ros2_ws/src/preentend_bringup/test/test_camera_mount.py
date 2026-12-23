"""Keep scanning cameras aimed at the car independently of TCP axis conventions."""

import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


def link_transforms(root, joints):
    result, pending = {'world': np.eye(4)}, list(root.findall('joint'))
    while pending:
        resolved = []
        for joint in pending:
            parent = joint.find('parent').get('link')
            if parent not in result:
                continue
            origin, motion = np.eye(4), np.eye(4)
            element = joint.find('origin')
            if element is not None:
                origin[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
                origin[:3, :3] = rpy_matrix(np.fromstring(element.get('rpy', '0 0 0'), sep=' '))
            kind, value = joint.get('type'), joints.get(joint.get('name'), 0.)
            if kind in ('prismatic', 'revolute', 'continuous'):
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                axis /= np.linalg.norm(axis)
                if kind == 'prismatic':
                    motion[:3, 3] = value*axis
                else:
                    x, y, z = axis
                    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                    motion[:3, :3] = np.eye(3)+np.sin(value)*cross+(1-np.cos(value))*(cross@cross)
            result[joint.find('child').get('link')] = result[parent]@origin@motion
            resolved.append(joint)
        assert resolved, 'Disconnected robot description'
        pending = [joint for joint in pending if joint not in resolved]
    return result


@pytest.mark.parametrize('viewpoint', ['viewpoint1', 'viewpoint2', 'viewpoint3', 'viewpoint4'])
@pytest.mark.parametrize('robot', ['robot_1', 'robot_2'])
def test_scanning_camera_pose_survives_tcp_rotation(viewpoint, robot):
    description = Path(get_package_share_directory('preentend_description'))/'urdf/preentend.urdf.xacro'
    model = ET.fromstring(xacro.process_file(str(description)).toxml())
    srdf = Path(get_package_share_directory('preentend_moveit_config'))/'config/preentend.srdf'
    state = next(s for s in ET.parse(srdf).getroot().findall('group_state') if s.get('name') == viewpoint)
    joints = {joint.get('name'): float(joint.get('value')) for joint in state.findall('joint')}
    frames = link_transforms(model, joints)
    camera = np.linalg.inv(frames['base_link'])@frames[robot+'_camera_depth_frame']
    toward_car = np.array([0., 0., 1.])-camera[:3, 3]
    # The scan viewpoints should aim near the car center, well inside the 55-degree half FOV.
    assert camera[:3, 0]@toward_car/np.linalg.norm(toward_car) > math.cos(math.radians(20))
    for rotation in ('0 0 0', '0.3 -0.6 1.1', '1.5707963267948966 0 1.5707963267948966'):
        changed = copy.deepcopy(model)
        for joint in changed.findall('joint'):
            if joint.get('name').endswith('eef_tcp_joint'):
                joint.find('origin').set('rpy', rotation)
        moved = link_transforms(changed, joints)
        pose = np.linalg.inv(moved['base_link'])@moved[robot+'_camera_depth_frame']
        np.testing.assert_allclose(pose, camera, atol=1.e-12)

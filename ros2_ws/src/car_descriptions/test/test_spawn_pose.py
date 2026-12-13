import math

import pytest
from geometry_msgs.msg import TransformStamped
from tf2_ros import LookupException

from car_descriptions.spawn_pose import pose_in_world, quaternion_to_rpy


class FakeBuffer:
    def lookup_transform(self, target, source, stamp, timeout):
        assert (target, source) == ('world', 'base_link')
        result = TransformStamped()
        result.transform.translation.x = 2.0
        result.transform.translation.z = 0.2
        result.transform.rotation.z = math.sin(math.pi / 4)
        result.transform.rotation.w = math.cos(math.pi / 4)
        return result


def test_pose_is_composed_with_base_transform():
    pose = pose_in_world(FakeBuffer(), x=1., y=0., z=0.3, yaw=math.pi / 4)
    assert pose.position.x == pytest.approx(2.0)
    assert pose.position.y == pytest.approx(1.0)
    assert pose.position.z == pytest.approx(0.5)
    assert quaternion_to_rpy(pose.orientation)[2] == pytest.approx(3 * math.pi / 4)


def test_missing_transform_fails():
    class MissingBuffer:
        def lookup_transform(self, *args, **kwargs):
            raise LookupException('missing frame')
    with pytest.raises(RuntimeError, match='transform unavailable'):
        pose_in_world(MissingBuffer())

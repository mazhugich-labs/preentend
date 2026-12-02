import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

from preentend_wash.rinse_motion import (
    PairCollision, PassPlanningError, Planner, UnreachableStroke, retime_pair, stroke_variants,
)
from preentend_wash.rinse_plan_view import Stroke
from preentend_wash.rinse_plan_view_node import defects, tube
from visualization_msgs.msg import Marker
from preentend_wash.wash_cell import TCP_OFFSET


class RecoveryTest(unittest.TestCase):
    def test_two_snakes_only_connect_dry_at_the_group_boundary(self):
        planner = Planner.__new__(Planner)
        planner.names = []
        planner.state = SimpleNamespace(joint_state=SimpleNamespace(position=[]))
        planner.speed_factor = 1.
        path = (["joint"], np.array([0., 1.]), np.array([[0.], [1.]]))
        planner.work = Mock(return_value=path)
        planner.connect = Mock()
        planner.combine_wet = Mock()
        planner.check_wet_endpoints = Mock()
        planner.return_home = Mock()
        planner.checkpoint = Mock()
        planner.phases = []
        base = (np.array([0., 1.]), np.zeros((2, 3)), np.tile(Rotation.identity().as_quat(), (2, 1)))
        arm = SimpleNamespace(strokes=[Stroke(name, True, *base) for name in ("snake_wrap", "snake_side")])

        planner.run((arm, arm))

        self.assertEqual([call.args[1] for call in planner.connect.call_args_list], ["approach", "transfer"])
        self.assertEqual([call.args[1] for call in planner.combine_wet.call_args_list], ["snake_wrap", "snake_side"])
        planner.check_wet_endpoints.assert_called_once_with([path, path])
        np.testing.assert_array_equal(planner.combine_wet.call_args_list[0].args[0][0][2], path[2])
        np.testing.assert_array_equal(planner.combine_wet.call_args_list[0].args[0][1][2], path[2])
        np.testing.assert_array_equal(planner.combine_wet.call_args_list[1].args[0][1][2], path[2])

    def test_wrap_rejects_colliding_endpoints_before_moving_either_arm(self):
        planner = Planner.__new__(Planner)
        planner.speed_factor = 1.
        collision = PairCollision("snake_wrap endpoints", [("left_end_effector_link", "right_camera_link")])
        planner.check_wet_endpoints = Mock(side_effect=collision)
        path = (["joint"], np.array([0., 1.]), np.array([[0.], [1.]]))
        planner.work = Mock(return_value=path)
        planner.checked_pair = Mock()
        stroke = Stroke("snake_wrap", True, path[1], np.zeros((2, 3)),
                        np.tile(Rotation.identity().as_quat(), (2, 1)))
        with self.assertRaises(PairCollision):
            planner.try_pair(1, (stroke, stroke), ("left", "right"), 0)
        planner.checked_pair.assert_not_called()

    def test_side_candidate_preserves_original_and_mirrors_clearance(self):
        q = Rotation.identity().as_quat()
        base = Stroke("side", True, np.array([0., 1.]), np.array([[0., 0., 0.], [1., 0., 0.]]),
                      np.array([q, q]))
        for side, sign in (("left", 1.), ("right", -1.)):
            adjusted = list(stroke_variants(base, side, lowest=True))[-1]
            tcp = adjusted.positions + Rotation.from_quat(adjusted.quaternions).apply(TCP_OFFSET)
            np.testing.assert_allclose(tcp, base.positions + TCP_OFFSET + [0., sign*.08, .08])
            self.assertIs(list(stroke_variants(base, side, lowest=True))[0], base)

    def test_timing_keeps_both_arms_moving_and_can_lead_either_arm(self):
        t = np.array([0., .5, 1., 2.])
        paths = [(["left"], t, np.arange(4)), (["right"], t, np.arange(4))]
        for lead in (.16, -.16):
            left, right = retime_pair(paths, lead)
            self.assertAlmostEqual(left[1][-1], right[1][-1])
            self.assertTrue(np.all(np.diff(left[1]) > 0.))
            self.assertTrue(np.all(np.diff(right[1]) > 0.))
            self.assertAlmostEqual(right[1][1] - left[1][1], np.sqrt(8.) * lead)

    def test_pair_retries_timing_only_for_collision_between_arms(self):
        planner = Planner.__new__(Planner)
        delays = []
        def combine(paths, surface, spray, minimum, *, lead=0.):
            delays.append(lead)
            if lead == 0.:
                raise PairCollision(surface, [("left_end_effector_link", "right_camera_link")])
        planner.combine = combine
        planner.combine_wet([object(), object()], "wrap", 1.)
        self.assertEqual(delays, [0., .16])

    def test_collision_with_car_is_not_retried_with_timing(self):
        planner = Planner.__new__(Planner)
        delays = []
        def combine(paths, surface, spray, minimum, *, lead=0.):
            delays.append(lead)
            raise PairCollision(surface, [("left_end_effector_link", "car")])
        planner.combine = combine
        with self.assertRaises(PairCollision):
            planner.combine_wet([object(), object()], "side", 1.)
        self.assertEqual(delays, [0.])

    def test_timing_attempts_are_bounded_when_both_arms_conflict(self):
        planner = Planner.__new__(Planner)
        delays = []
        def combine(paths, surface, spray, minimum, *, lead=0.):
            delays.append(lead)
            raise PairCollision(surface, [("right_end_effector_link", "left_camera_link")])
        planner.combine = combine
        with self.assertRaises(PairCollision):
            planner.combine_wet([object(), object()], "wrap", 1.)
        self.assertEqual(delays, [0., .16, -.16, .27, -.27])

    def test_unreachable_strip_marks_only_the_failing_arm(self):
        stroke = Stroke("side", True, np.array([0., 1.]), np.array([[0., 0., 0.], [0., 1., 0.]]),
                        np.tile(Rotation.identity().as_quat(), (2, 1)))
        error = PassPlanningError(4, (stroke, stroke), UnreachableStroke("right", stroke))
        diagnostic = defects({"uncovered_m": [], "unknown_m": []}, error.strokes)
        self.assertIn("4", error.explanation)
        self.assertEqual([marker.ns for marker in diagnostic.markers[1:]], ["unreachable_right"])
        self.assertEqual(diagnostic.markers[-1].type, Marker.TRIANGLE_LIST)
        self.assertEqual(len(diagnostic.markers[-1].points), 36)

    def test_route_marker_has_width_in_both_viewing_planes(self):
        marker = tube("left", [[0., 0., 0.], [1., 0., 0.], [1., 0., 0.]],
                      (1., 1., 1., 1.), .015)
        self.assertEqual(marker.type, Marker.TRIANGLE_LIST)
        points = np.array([[p.x, p.y, p.z] for p in marker.points])
        self.assertEqual(len(points), 36)
        self.assertGreater(np.ptp(points[:, 1]), .02)
        self.assertGreater(np.ptp(points[:, 2]), .02)

    def test_failed_pair_discards_staged_approach(self):
        planner = Planner.__new__(Planner)
        planner.state = SimpleNamespace(joint_state=SimpleNamespace(position=[0.]))
        planner.phases = [{"surface": "previous"}]
        planner.speed_factor = 1.
        planner.work = lambda *args: object()
        def connect(*args):
            planner.phases.append({"surface": "approach"})
            planner.state.joint_state.position = [1.]
        planner.connect = connect
        def fail(*args):
            raise RuntimeError("failed transition")
        planner.combine_wet = fail
        planner.checkpoint = lambda: None
        base = Stroke("wrap", True, np.array([0., 1.]), np.zeros((2, 3)),
                      np.tile(Rotation.identity().as_quat(), (2, 1)))
        with self.assertRaisesRegex(RuntimeError, "failed transition"):
            planner.pair(1, (base, base), ("left", "right"))
        self.assertEqual(planner.state.joint_state.position, [0.])
        self.assertEqual(planner.phases, [{"surface": "previous"}])

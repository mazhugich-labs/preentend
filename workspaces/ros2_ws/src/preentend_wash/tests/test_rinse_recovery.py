import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

from preentend_wash.rinse_motion import (
    PairCollision, PassPlanningError, Planner, UnreachableStroke, retime_pair, side_profile, side_sections, stroke_variants,
)
from preentend_wash.rinse_plan_view import Stroke
from preentend_wash.rinse_plan_view_node import defects, tube
from visualization_msgs.msg import Marker
from preentend_wash.wash_cell import TCP_OFFSET


class RecoveryTest(unittest.TestCase):
    def test_wrap_clears_the_whole_tool_and_preserves_end_times(self):
        from preentend_wash.rinse_clearance import fit_wrap, tool_hull
        stroke = Stroke("snake_wrap", True, np.arange(3.),
                        np.zeros((3, 3)), np.tile(Rotation.identity().as_quat(), (3, 1)))
        fitted = fit_wrap(stroke, np.array([[-1., 0., 0., -.1]]))
        self.assertEqual(len(fitted.positions), 5)
        self.assertLess(fitted.positions[:, 0].max() + tool_hull()[:, 0].max(), -.1)
        np.testing.assert_array_equal(fitted.times[[0, -1]], [0., 2.])
        self.assertFalse(stroke.positions.any())

    def side_pair(self):
        x = np.array([0., -1., -2., -1., 0., 1., 2., 1., 0., -1., -2.])
        return tuple(Stroke("snake_side", True, np.arange(len(x)) + 15.,
                            np.column_stack((x, np.full_like(x, sign), np.zeros_like(x))),
                            np.tile(Rotation.identity().as_quat(), (len(x), 1))) for sign in (1., -1.))

    def test_sections_cover_both_sides_without_skipping_turns(self):
        pair = self.side_pair()
        sections = list(side_sections(pair))
        self.assertEqual(len(sections), 3)
        for side, original in enumerate(pair):
            parts = [section[side] for section in sections]
            for a, b in zip(parts, parts[1:]):
                np.testing.assert_array_equal(a.positions[-1], b.positions[0])
            np.testing.assert_array_equal(np.vstack([parts[0].positions, *[s.positions[1:] for s in parts[1:]]]),
                                          original.positions)
            self.assertTrue(all(s.times[0] == 0. for s in parts))
            self.assertEqual(sum(s.times[-1] for s in parts), original.times[-1] - original.times[0])

    def test_steering_preserves_tcp_and_limits_rail(self):
        for sign, stroke in zip((1, -1), self.side_pair()):
            xyz, rotation, rails = side_profile(stroke, sign, -2.77, 2.77, 18.)
            np.testing.assert_allclose(xyz + rotation.apply(TCP_OFFSET), stroke.positions + TCP_OFFSET)
            self.assertAlmostEqual(np.max(abs(rails)), 2.76)
            self.assertAlmostEqual(rotation.as_rotvec()[6, 2], sign * np.deg2rad(18.))

    def test_optional_mode_falls_back_only_if_needed(self):
        planner = Planner.__new__(Planner)
        planner.side_mode = "egor_v2"
        planner.continuous_sides = Mock(side_effect=[True, False])
        planner.pair = Mock()
        pair = self.side_pair()
        planner.plan_pass(2, pair, ("left", "right"))
        planner.pair.assert_not_called()
        planner.plan_pass(2, pair, ("left", "right"))
        planner.pair.assert_called_once()

    def test_david_v1_does_not_split_or_steer(self):
        pair = self.side_pair()
        planner = Planner.__new__(Planner)
        planner.side_mode = "david_v1"
        planner.continuous_sides = Mock()
        planner.pair = Mock(side_effect=UnreachableStroke("left", pair[0]))
        with self.assertRaises(PassPlanningError):
            planner.plan_pass(2, pair, ("left", "right"))
        planner.pair.assert_called_once()
        planner.continuous_sides.assert_not_called()

    def test_partial_side_recovery_rolls_back_both_arms(self):
        pair = self.side_pair()
        planner = Planner.__new__(Planner)
        planner.phases, planner.state = ["wrap"], [0., 0.]
        planner.side_mode = "egor_v1"
        def attempt(index, strokes, sides, **kwargs):
            if strokes is pair or len(planner.phases) > 1:
                raise UnreachableStroke("left", strokes[0])
            planner.phases.extend(["transfer", "snake_side"])
            planner.state[:] = [1., 1.]
        planner.pair = Mock(side_effect=attempt)
        with self.assertRaises(PassPlanningError):
            planner.plan_pass(2, pair, ("left", "right"))
        self.assertEqual(planner.pair.call_count, 3)
        self.assertEqual(planner.phases, ["wrap"])
        self.assertEqual(planner.state, [0., 0.])

    def test_two_snakes_only_connect_dry_at_the_group_boundary(self):
        planner = Planner.__new__(Planner)
        planner.names = []
        planner.planes = None
        planner.side_mode = "egor_v1"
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

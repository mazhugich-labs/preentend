import unittest

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from preentend_trajectory_planner.rinse_coverage import nozzle_hits
from preentend_trajectory_planner.rinse_plan import (
    RinseProfile, SIDE_STANDOFF_M, WRAP_STANDOFF_M, centerline_clearance, fit_wrap_lane,
    nozzle_pitch, poses_for_pass, project_side_path, route_segments, snake_strokes, wet_turn,
)
from preentend_trajectory_planner.scan_envelope import reserve_side_clearance
from preentend_trajectory_planner.surface_rays import SurfaceRays


class RinsePlanTest(unittest.TestCase):
    def test_limit_side_slope_keeps_the_clearance_and_leaves_gradual_depth_unchanged(self):
        from preentend_trajectory_planner.rinse_plan import limit_side_slope

        xz = np.column_stack((np.arange(5) * .1, np.zeros(5)))
        clearances = np.array([1., 1., 1.2, 1.03, 1.06])
        limited = limit_side_slope(xz, clearances)
        np.testing.assert_allclose(limited, [1.14, 1.17, 1.2, 1.17, 1.14])
        np.testing.assert_allclose(limit_side_slope(xz, [1., 1.02, 1.04, 1.04, 1.03]),
                                   [1., 1.02, 1.04, 1.04, 1.03])

    def test_wrap_matches_the_higher_shoulder_of_either_orientation(self):
        from preentend_trajectory_planner.rinse_plan import orient_wrap

        center = 1.5
        x = np.linspace(-2., 2., 101)
        vertices = np.column_stack((x + center, np.zeros_like(x), 1.2 + .12 * x))
        lane = np.array([[2.35, .6, .3], [0., .6, 1.75], [-2.35, .6, .3]]) + [center, 0., 0.]
        remap = [2. * center, 0., 0.]

        flipped, = orient_wrap([lane], vertices, center)
        np.testing.assert_allclose(flipped, lane * [-1., 1., 1.] + remap)
        unchanged, = orient_wrap([lane], vertices * [-1., 1., 1.] + remap, center)
        np.testing.assert_array_equal(unchanged, lane)
        vertices[:, 2] = 1.2
        symmetric, = orient_wrap([lane], vertices, center)
        np.testing.assert_array_equal(symmetric, lane)

    def test_midplane_clearance_includes_the_tool_body_and_a_margin(self):
        points = np.array([[.3, .4, 0.], [0., 0., .2]])
        tcp = np.array([.2, -.1, .1])
        self.assertAlmostEqual(centerline_clearance(points + tcp, tcp), .54)

    def test_outer_track_corrects_standoff_even_when_the_roof_ends_inboard(self):
        x = np.linspace(2., -2., 120)
        near_edge = np.column_stack((x, np.full_like(x, .64), np.full_like(x, 1.15)))
        far_edge = near_edge * [1., -1., 1.] - [0., 0., .04]
        mesh_samples = cKDTree(np.concatenate((near_edge, far_edge)))
        lane = np.column_stack((x, np.full_like(x, .76), np.full_like(x, 1.56)))
        fitted = fit_wrap_lane(lane, 0., mesh_samples)
        distance, _ = mesh_samples.query(fitted[20:-20])

        np.testing.assert_allclose(fitted[:, :2], lane[:, :2])
        np.testing.assert_allclose(distance, WRAP_STANDOFF_M, atol=.006)
        np.testing.assert_array_equal(fitted[[0, -1]], lane[[0, -1]])
        np.testing.assert_allclose(fit_wrap_lane(lane[::-1], 0., mesh_samples), fitted[::-1])

    def test_outer_track_backs_away_from_a_surface_inside_the_standoff(self):
        x = np.linspace(2., -2., 120)
        roof = np.column_stack((x, np.full_like(x, .76), np.full_like(x, 1.15)))
        mesh_samples = cKDTree(np.concatenate((roof, roof * [1., -1., 1.])))
        lane = roof + [0., 0., .30]
        fitted = fit_wrap_lane(lane, 0., mesh_samples)
        distance, _ = mesh_samples.query(fitted[20:-20])

        np.testing.assert_allclose(distance, WRAP_STANDOFF_M)

    def test_wet_connector_follows_depth_where_its_chord_misses_the_side(self):
        from functools import partial

        # Lift the middle of the car flank outward while the stencil turns across it.
        vertices = np.array([[-1., .6, 0.], [0., 1., 0.], [1., .6, 0.],
                             [-1., .6, 1.], [0., 1., 1.], [1., .6, 1.]])
        faces = np.array([[0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4]])
        planes = np.array([[0., 1., 0., -.4], [0., -1., 0., -.4]])
        project = partial(project_side_path, vertices=vertices, faces=faces, center_y=0., planes=planes)
        first = np.array([[-.9, .95, .75], [-.8, 1.03, .75]])
        following = np.array([[.8, 1.03, .45], [.9, .95, .45]])
        _, turn, _ = route_segments([first, following], project)
        reference = wet_turn(first, following)

        np.testing.assert_array_equal(turn[:, [0, 2]], reference[:, [0, 2]])
        self.assertAlmostEqual(turn[len(turn) // 2, 1], 1. + SIDE_STANDOFF_M, delta=.04)
        self.assertGreater(turn[len(turn) // 2, 1], reference[len(turn) // 2, 1] + .25)
        self.assertGreater(turn[len(turn) // 2, 1], turn[0, 1] + .20)

    def test_wet_connector_is_a_straight_segment(self):
        first = np.array([[0., 0., 1.], [1., 0., 1.]])
        next_lane = np.array([[1., .3, 1.], [0., .3, 1.]])
        turn = wet_turn(first, next_lane)
        np.testing.assert_allclose(turn[:, [0, 2]], np.ones((len(turn), 2)))
        np.testing.assert_allclose(turn[:, 1], np.arange(1, 12) * .025)

    def test_side_poses_restore_the_template_tcp_on_both_sides(self):
        tcp_offset = np.array([.344, 0., .155])
        for side in (1., -1.):
            tcp = np.array([[1., side * 1.2, .9], [0., side * 1.2, 1.1]])
            positions, quaternions = poses_for_pass(tcp, "side", side, tcp_offset)
            orientation = Rotation.from_quat(quaternions)

            np.testing.assert_allclose(positions + orientation.apply(tcp_offset), tcp, atol=1e-12)
            np.testing.assert_allclose(orientation.apply([1., 0., 0.]),
                                       [[0., -side, 0.], [0., -side, 0.]], atol=1e-12)
            self.assertTrue(np.all(positions[:, 2] > tcp[:, 2]))
            np.testing.assert_allclose(orientation.apply([0., 0., 1.]) @ (tcp[1] - tcp[0]), 0., atol=1e-12)

    def test_wrap_points_inwards_from_front_through_roof_to_rear(self):
        alpha = np.linspace(0., np.pi, 61)
        tcp = np.column_stack((np.cos(alpha), np.full(len(alpha), .4), np.sin(alpha)))
        for points in (tcp, tcp[::-1]):
            _, quaternions = poses_for_pass(points, "wrap", 1., np.zeros(3))
            spray = Rotation.from_quat(quaternions).apply([1., 0., 0.])
            tilt = np.deg2rad(15.)
            np.testing.assert_allclose(spray[30], [0., -np.sin(tilt), -np.cos(tilt)], atol=1e-10)
            self.assertTrue(np.all(np.einsum("ij,ij->i", points[:, [0, 2]], spray[:, [0, 2]]) < -.96))
            wide = Rotation.from_quat(quaternions).apply([0., 0., 1.])
            np.testing.assert_allclose(np.sum(wide * np.gradient(points, axis=0), axis=1), 0., atol=1e-12)

    def test_working_strokes_are_mirrored_and_leave_a_gap_at_the_group_boundary(self):
        offset = np.array([.344, 0., .155])
        profile = RinseProfile(np.array([offset]), offset, (.25, .55), 40., np.array([.1, .4]), .2)
        top = np.array([[1., .4, .4], [0., .4, 1.], [-1., .4, .4]])
        flank = np.array([[1., 1., .6], [-1., 1., .6]])
        groups = {"front_top_rear": [top, top[::-1] + [0., .2, 0.]],
                  "side": [flank, flank[::-1] - [0., 0., .2]]}
        left, right = [snake_strokes(groups, sign, .2, profile) for sign in (1., -1.)]
        self.assertEqual([stroke["surface"] for stroke in left], ["snake_wrap", "snake_side"])
        self.assertEqual(left[0]["time_s"][-1], left[1]["time_s"][0])
        for pair in zip(left, right, strict=True):
            self.assertTrue(all(stroke["spray"] for stroke in pair))
            self.assertTrue(np.all(np.diff(pair[0]["time_s"]) > 0.))
            a, b = (stroke["position_m"] + Rotation.from_quat(stroke["quaternion_xyzw"]).apply(offset)
                    for stroke in pair)
            np.testing.assert_allclose(a[:, 1] + b[:, 1], .4, atol=1e-12)
            np.testing.assert_allclose(a[:, [0, 2]], b[:, [0, 2]], atol=1e-12)
            self.assertFalse(np.any((a[:, 1] > .61) & (a[:, 1] < .99)))
        for stroke, lanes in zip(left, groups.values(), strict=True):
            self.assertGreater(len(stroke["time_s"]), sum(map(len, lanes)))

    def test_nozzle_pitch_includes_bank_span_and_fan_overlap(self):
        profile = RinseProfile(np.array([[0., 0., 0.], [0., 0., .36]]), np.zeros(3),
                               (.25, .55), 40., np.array([.1, .4]), .2)
        self.assertAlmostEqual(nozzle_pitch(profile), .55 * (.36 + .7 * .4))

    def test_coverage_excludes_hits_behind_the_surface_or_outside_the_fan(self):
        triangles = np.array([[[.3, -1., -1.], [.3, 1., -1.], [.3, 0., 1.]]])
        profile = RinseProfile(np.zeros((1, 3)), np.zeros(3), (.25, .55), 40., np.array([.1, .4]), .2)
        points = np.array([[.3, 0., 0.], [.4, 0., 0.], [.3, .12, 0.]])
        normals = np.tile([-1., 0., 0.], (len(points), 1))
        hits = nozzle_hits(points, normals, np.zeros(3), Rotation.identity(), profile,
                           SurfaceRays(triangles))

        np.testing.assert_array_equal(hits, [0])

    def test_coverage_accepts_a_hit_at_the_mesh_distance_tolerance(self):
        triangles = np.array([[[.01, -1., -1.], [.01, 1., -1.], [.01, 0., 1.]]])
        profile = RinseProfile(np.zeros((1, 3)), np.zeros(3), (.005, .1), 40., np.array([.1, .4]), .2)
        points = np.array([[.02, 0., 0.]])
        normals = np.array([[-1., 0., 0.]])
        hits = nozzle_hits(points, normals, np.zeros(3), Rotation.identity(), profile,
                           SurfaceRays(triangles))

        np.testing.assert_array_equal(hits, [0])

    def test_clearance_accounts_for_both_sides_before_mirroring(self):
        planes = np.array([[0., 1., 0., -1.25], [0., -1., 0., -.95]])
        points = np.array([[0., 1.30, .8], [1., 1.7, .85]])

        result = reserve_side_clearance(points, .25, planes, .065)

        np.testing.assert_allclose(result[:, 1], [1.515, 1.7])
        np.testing.assert_array_equal(result[:, [0, 2]], points[:, [0, 2]])

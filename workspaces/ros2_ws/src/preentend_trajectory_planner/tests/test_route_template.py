import unittest

import numpy as np

from preentend_trajectory_planner.route_template import build_template, mirror_template, place_template


class RouteTemplateTest(unittest.TestCase):
    def test_horizontal_side_template_is_clipped_and_projected_on_tapered_mesh(self):
        # The top of this wedge ends sooner along X and recedes along Y.
        vertices = np.array([[x, y, z] for z, half_length, half_width in
                             ((0., 2., 1.), (2., .8, .55))
                             for x in (-half_length, half_length) for y in (-half_width, half_width)])
        faces = np.array([[0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3],
                          [0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6],
                          [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]])
        from preentend_trajectory_planner.route_template import mesh_passes
        lanes = mesh_passes(vertices, faces, side_levels=(.8, .5, .2), horizontal_side=True)["side"]

        self.assertEqual(len(lanes), 3)
        for lane, height in zip(lanes, (1.6, 1., .4), strict=True):
            np.testing.assert_allclose(lane[:, 2], height)
            np.testing.assert_allclose(lane[:, 1], 1.35 - .225 * height)
            extent = 2. - .6 * height
            ends = np.array([lane[:, 0].max(), -lane[:, 0].min()])
            self.assertTrue(np.all(ends <= extent + 1e-8))
            self.assertTrue(np.all(ends > extent - .05))
        self.assertGreater(lanes[0][0, 0], lanes[0][-1, 0])
        self.assertLess(lanes[1][0, 0], lanes[1][-1, 0])

    def test_combines_front_roof_and_rear_on_one_side(self):
        lower = np.array([-2., -.8, 0.])
        upper = np.array([3., 1.2, 1.5])
        routes = build_template(lower, upper)
        wrap = routes["front_top_rear"]
        side = routes["side"]

        self.assertGreater(wrap[0, 0], upper[0])
        self.assertLess(wrap[-1, 0], lower[0])
        self.assertGreater(wrap[:, 2].max(), upper[2])
        self.assertTrue(np.all(wrap[:, 1] > .2))
        np.testing.assert_allclose(side[:, 1], upper[1] + .35)
        self.assertTrue(np.all(np.diff(wrap[:, 1]) >= 0))
        self.assertTrue(np.all(np.diff(side[:, 2]) <= 0))
        np.testing.assert_allclose(wrap[[119, 239]][:, [0, 2]],
                                   wrap[[120, 240]][:, [0, 2]])
        np.testing.assert_allclose(side[[1, 3, 5], 0], side[[2, 4, 6], 0])

    def test_places_the_same_pattern_in_translated_bounds(self):
        lower = np.array([-2., -1., 0.])
        upper = np.array([2., 1., 1.4])
        translation = np.array([.6, -.2, .1])
        reference = build_template(lower, upper)
        moved = build_template(lower + translation, upper + translation)

        for group in reference:
            np.testing.assert_allclose(moved[group], reference[group] + translation, atol=1e-12)

    def test_places_side_stripes_over_taper_and_slope_without_changing_the_wrap(self):
        xz = np.array([[-2., 0.], [2., 0.], [2., .8], [-2., 1.6]])
        outer = .85 - .11 * xz[:, 0] + .09 * xz[:, 1]
        floor = .45
        # Two layers share a silhouette. The route follows the first visible one from +Y.
        vertices = np.vstack((
            np.column_stack((xz[:, 0], -.7 * np.ones(len(xz)), xz[:, 1] + floor)),
            np.column_stack((xz[:, 0], outer, xz[:, 1] + floor)),
        ))
        faces = np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])

        routes = place_template(vertices, faces)
        x, y, z = routes["side"].T

        np.testing.assert_allclose(y, 1.20 - .11 * x + .09 * (z - floor), atol=1e-7)
        lanes = routes["side"].reshape(4, -1, 3).copy()
        lanes[1::2] = lanes[1::2, ::-1]
        self.assertGreater(lanes[0, -1, 2] - lanes[0, 0, 2], .35)
        self.assertTrue(np.all(np.diff(lanes[:, :, 2], axis=0) < 0))
        reference = build_template(vertices.min(axis=0), vertices.max(axis=0))
        np.testing.assert_array_equal(routes["front_top_rear"], reference["front_top_rear"])

    def test_mirrors_both_lines_across_the_car_center_without_changing_the_order(self):
        lower = np.array([-2., -.8, 0.])
        upper = np.array([3., 1.2, 1.5])
        center_y = .2
        original = build_template(lower, upper)
        mirrored = mirror_template(original, center_y)

        self.assertEqual(set(mirrored), set(original))
        for name, route in original.items():
            reflected = mirrored[name]
            np.testing.assert_array_equal(reflected[:, [0, 2]], route[:, [0, 2]])
            np.testing.assert_allclose(reflected[:, 1] + route[:, 1], 2. * center_y)
            self.assertTrue(np.all(reflected[:, 1] < center_y))

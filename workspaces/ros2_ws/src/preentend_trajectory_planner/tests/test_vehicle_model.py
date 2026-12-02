import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.sparse import csr_matrix
from scipy.spatial import Delaunay

from preentend_trajectory_planner import membrane
from preentend_trajectory_planner.mesh_io import read_mesh
from preentend_trajectory_planner.surface_fairing import fair_surface
from preentend_trajectory_planner.vehicle_model import build_vehicle_model, reconstruct_vehicle


def ellipsoid(axes, center):
    azimuth, polar = np.meshgrid(np.linspace(0, 2 * np.pi, 181), np.linspace(0, np.pi, 91))
    points = np.stack([np.cos(azimuth) * np.sin(polar),
                       np.sin(azimuth) * np.sin(polar), np.cos(polar)], axis=-1).reshape(-1, 3)
    return points * axes + center


def write_scan(path, points):
    with path.open("wb") as stream:
        stream.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\n"
                     "property float x\nproperty float y\nproperty float z\nend_header\n".encode())
        points.astype("<f4").tofile(stream)


def roof_height(vertices, center):
    near = np.linalg.norm(vertices[:, :2] - center, axis=1) < .055
    return vertices[near, 2].max()


class VehicleModelTest(unittest.TestCase):
    def setUp(self):
        self.body = ellipsoid([1., .6, .5], [.4, -.3, .8])

    def test_surface_fairing_removes_waves_on_an_unevenly_sampled_curved_panel(self):
        columns = np.r_[np.linspace(-.5, -.05, 19, endpoint=False), np.linspace(-.05, .50, 29)]
        grid = np.meshgrid(columns, np.linspace(-.5, .5, 33))
        x, y = (axis.ravel() for axis in grid)

        def height(x, y):
            return .8 + .70 * x ** 2 - .38 * y ** 2 + .12 * x * y

        ripple = .017 * np.sin(2 * np.pi * x / .095) * np.cos(2 * np.pi * y / .10)
        vertices = np.column_stack((x, y, height(x, y) + ripple))
        faces = Delaunay(vertices[:, :2]).simplices

        center = np.array([-.65, 0., .1])
        smooth = fair_surface(vertices, faces, center, .2, .12, np.zeros(len(vertices)))
        anchored = fair_surface(vertices, faces, center, .2, .12, np.full(len(vertices), .75))

        middle = (abs(x) < .33) & (abs(y) < .31)
        error = smooth[:, 2] - height(*smooth[:, :2].T)
        self.assertLess(np.std(error[middle]), .25 * np.std(ripple[middle]))
        self.assertLess(np.linalg.norm(smooth - vertices, axis=1).max(), .028)
        inward = np.linalg.norm(vertices - center, axis=1) - np.linalg.norm(anchored - center, axis=1)
        self.assertLess(inward.max(), .007)

    def test_polishing_suppresses_ripples_with_bounded_motion(self):
        directions, faces = membrane.spherical_shell(3)
        edges, _ = membrane.shared_edges(faces)
        graph = membrane.neighbors(edges, len(directions))
        scaled = directions * [1., .6, .5]
        _, curvature = membrane.stiffness(graph, scaled, edges)
        ray_lengths = np.linalg.norm(scaled, axis=1)
        profile = 1. + .07 * directions[:, 0]
        ripple = .025 * np.sin(24 * directions[:, 1]) * np.cos(20 * directions[:, 2])
        radius = profile + ripple

        polished = membrane.polish_radii(radius, ray_lengths, curvature)

        self.assertLess(np.std((polished - profile) * ray_lengths),
                        .6 * np.std(ripple * ray_lengths))
        self.assertLessEqual(np.max(abs(polished - radius) * ray_lengths), .015 + 1e-10)
        self.assertGreater(polished[directions[:, 0] > .8].mean()
                           - polished[directions[:, 0] < -.8].mean(), .115)

    def test_polishing_keeps_small_radial_corrections_consistent_across_ray_lengths(self):
        radius = np.array([1.001, .999])
        lengths = np.array([.5, 2.])
        curvature = csr_matrix([[.5, -.5], [-.5, .5]])

        polished = membrane.polish_radii(radius, lengths, curvature)

        np.testing.assert_allclose(polished, [1. + .001 / 27., 1. - .001 / 27.],
                                   rtol=0., atol=6e-6)

    def test_builds_a_closed_mesh_in_scan_coordinates(self):
        with tempfile.TemporaryDirectory() as directory:
            scan = Path(directory) / "merged.ply"
            target = Path(directory) / "vehicle_mesh.ply"
            write_scan(scan, self.body)
            build_vehicle_model(scan, target, .035)
            vertices, faces = read_mesh(target)

        np.testing.assert_allclose(vertices.min(axis=0), [-.6, -.9, .3], atol=.07)
        np.testing.assert_allclose(vertices.max(axis=0), [1.4, .3, 1.3], atol=.07)
        edges = np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
        _, uses = np.unique(edges, axis=0, return_counts=True)
        self.assertTrue(np.all(uses == 2))
        centroid = vertices.mean(axis=0)
        triangles = vertices[faces] - centroid
        volume = np.einsum("fi,fi->f", triangles[:, 0],
                           np.cross(triangles[:, 1], triangles[:, 2])).sum() / 6
        self.assertGreater(volume, 1.0)
        self.assertLess(volume, 1.4)

    def test_preserves_the_roof_when_the_underside_was_not_scanned(self):
        with tempfile.TemporaryDirectory() as directory:
            scan = Path(directory) / "merged.ply"
            target = Path(directory) / "vehicle_mesh.ply"
            write_scan(scan, self.body[self.body[:, 2] > .55])
            build_vehicle_model(scan, target)
            vertices, _ = read_mesh(target)

        near_center = np.linalg.norm(vertices[:, :2] - [.4, -.3], axis=1) < .08
        self.assertGreater(vertices[near_center, 2].max(), 1.25)
        self.assertLess(vertices[near_center, 2].min(), .65)
        self.assertGreaterEqual(vertices[:, 2].min(), .55)

    def test_discards_a_detached_cluster(self):
        with tempfile.TemporaryDirectory() as directory:
            scan = Path(directory) / "merged.ply"
            target = Path(directory) / "vehicle_mesh.ply"
            noise = ellipsoid([.1, .1, .1], [1.35, .64, 1.43])
            write_scan(scan, np.vstack([self.body, noise]))
            build_vehicle_model(scan, target)
            vertices, _ = read_mesh(target)

        self.assertLess(vertices[:, 1].max(), .4)

    def test_wrap_spans_interior_returns_below_a_panel(self):
        points = self.body.copy()
        roof = (np.abs(points[:, :2] - [.4, -.3]) < .13).all(axis=1) & (points[:, 2] > 1.15)
        points[roof, 2] -= .25

        vertices, _ = reconstruct_vehicle(points)

        self.assertAlmostEqual(roof_height(vertices, [.4, -.3]), 1.3, delta=.035)

    def test_wrap_follows_a_broad_change_in_the_body_profile(self):
        points = self.body.copy()
        taper = 1. - .24 * np.exp(-.5 * ((points[:, 0] - .4) / .31) ** 2)
        points[:, 1] = -.3 + (points[:, 1] + .3) * taper

        vertices, _ = reconstruct_vehicle(points)

        mid_height = abs(vertices[:, 2] - .8) < .08
        waist = mid_height & (abs(vertices[:, 0] - .4) < .05)
        shoulder = mid_height & (abs(vertices[:, 0] - .93) < .06)
        self.assertAlmostEqual(vertices[waist, 1].max() + .3, .46, delta=.025)
        self.assertGreater(vertices[shoulder, 1].max() - vertices[waist, 1].max(), .012)

    def test_builds_a_shell_for_a_small_scan(self):
        vertices, faces = reconstruct_vehicle(self.body * .18, voxel_m=.014)

        self.assertGreater(len(faces), 0)
        self.assertGreater(np.ptp(vertices[:, 2]), .10)

    def test_rejects_invalid_resolution_without_overwriting_output(self):
        with tempfile.TemporaryDirectory() as directory:
            scan = Path(directory) / "merged.ply"
            target = Path(directory) / "vehicle_mesh.ply"
            write_scan(scan, self.body)
            target.write_bytes(b"previous result")
            for invalid in (0., -1., float("nan"), float("inf")):
                with self.subTest(voxel_m=invalid):
                    with self.assertRaisesRegex(ValueError, "voxel_m must be finite and positive"):
                        build_vehicle_model(scan, target, invalid)
            self.assertEqual(target.read_bytes(), b"previous result")

import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

HAS_NUMPY = importlib.util.find_spec('numpy') is not None
HAS_SCIPY = importlib.util.find_spec('scipy') is not None


@unittest.skipUnless(HAS_NUMPY and HAS_SCIPY, 'numpy and scipy are required')
class MembraneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import numpy as np
        cls.np = np
        root = Path(__file__).resolve().parents[1]
        sys.path.insert(0, str(root / 'python'))
        from custom_perception.vehicle_membrane import reconstruct_vehicle
        cls.reconstruct = staticmethod(reconstruct_vehicle)
        cls.root = root
        azimuth, polar = np.meshgrid(np.linspace(0, 2 * np.pi, 90), np.linspace(0, np.pi, 45))
        sphere = np.stack((np.cos(azimuth) * np.sin(polar),
                           np.sin(azimuth) * np.sin(polar), np.cos(polar)), axis=-1).reshape(-1, 3)
        body = sphere * [1.0, 0.6, 0.5] + [0.4, -0.3, 0.8]
        cls.points = body[body[:, 2] > 0.55]

    def test_closed_shell_does_not_extend_below_observed_base(self):
        np = self.np
        vertices, faces = self.reconstruct(self.points, 0.035)
        edges = np.sort(faces[:, [[0, 1], [1, 2], [2, 0]]].reshape(-1, 2), axis=1)
        _, counts = np.unique(edges, axis=0, return_counts=True)
        self.assertTrue(np.all(counts == 2))
        self.assertGreaterEqual(vertices[:, 2].min(), self.points[:, 2].min() - 0.001)
        self.assertGreater(vertices[:, 2].max(), 1.2)

    def test_custom_membrane_options_and_validation(self):
        np = self.np
        default_vertices, faces = self.reconstruct(self.points, 0.035)
        vertices, changed_faces = self.reconstruct(
            self.points, 0.035, floor_height=0.3, contact_quantile=0.7,
            polish_limit_m=0.0, fairing_bandwidth_m=0.08)
        np.testing.assert_array_equal(faces, changed_faces)
        self.assertGreaterEqual(vertices[:, 2].min(), 0.3)
        self.assertGreater(np.max(np.abs(vertices - default_vertices)), 1e-4)
        for options in ({'contact_quantile': 1.1}, {'base_quantile': -0.1},
                        {'polish_limit_m': -1}, {'fairing_bandwidth_m': 0}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                self.reconstruct(self.points, 0.035, **options)

    def test_helper_creates_mesh_and_reports_invalid_input(self):
        np = self.np
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'input.xyz'
            target = Path(directory) / 'mesh.ply'
            self.points.astype(np.float32).tofile(source)
            environment = dict(os.environ, PYTHONPATH=str(self.root / 'python'))
            args = [sys.executable, str(self.root / 'scripts/membrane_reconstruct'),
                    str(source), str(target)]
            config = Path(directory) / 'options.yaml'
            config.write_text('contact_quantile: 0.7\npolish_limit_m: 0.0\n')
            subprocess.run(args + ['0.035', '--options', str(config)],
                           env=environment, check=True, capture_output=True)
            self.assertTrue(target.read_bytes().startswith(b'ply\nformat binary_little_endian'))
            failure = subprocess.run(args + ['0'], env=environment, capture_output=True, text=True)
            self.assertNotEqual(failure.returncode, 0)
            self.assertIn('voxel_m', failure.stderr)


if __name__ == '__main__':
    unittest.main()

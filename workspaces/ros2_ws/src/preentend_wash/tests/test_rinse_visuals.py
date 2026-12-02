from types import SimpleNamespace
import unittest

from geometry_msgs.msg import Transform
import numpy as np

from preentend_wash.rinse_visuals import FAN_TRIANGLES, SprayProjection


class SprayProjectionTest(unittest.TestCase):
    def test_outlets_always_have_visible_jets_when_water_is_on(self):
        class Mesh:
            def depths(self, origins, directions, far):
                return np.array([.3, np.inf, np.inf, np.inf, np.inf, *([np.inf] * 5)])

        nozzles = [SimpleNamespace(origin=(.344, 0., z), opening_deg=(40., 8.))
                   for z in (.1, .2)]
        projection = SprayProjection(Mesh(), nozzles, .55)
        transform = Transform()
        transform.rotation.w = 1.
        mesh = projection.triangles(transform)

        self.assertEqual(len(mesh), 2 * len(FAN_TRIANGLES) * 3)
        self.assertAlmostEqual(mesh[:, 0].max(), .55)

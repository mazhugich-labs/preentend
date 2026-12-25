import math
import unittest
import xml.etree.ElementTree as ET

from preentend_wash.vehicle_placement import (
    VehiclePlacement, collision_box, fits_scan, place_car,
)


def model():
    return ET.fromstring("""<model><pose>0.5 0 0 0 0 0</pose><link>
      <collision><pose>0 0 0.75 0 0 0</pose><geometry><box><size>4 2 1.5</size>
      </box></geometry></collision><visual><pose>1 0 0 0 0 0</pose>
      <geometry><mesh><scale>2 2 2</scale></mesh></geometry></visual>
      </link></model>""")


class PlacementTests(unittest.TestCase):
    def test_scaled_rotated_collision_is_in_world_frame(self):
        car = place_car(model(), VehiclePlacement(.2, -.1, math.pi / 2, .5))
        size, center, rotation = collision_box(car)
        self.assertEqual(size, [2., 1., .75])
        self.assertEqual(center, (.2, -.1, .375))
        self.assertAlmostEqual(rotation[2], math.sqrt(.5))
        self.assertEqual(car.findtext("link/visual/geometry/mesh/scale"), "1.0 1.0 1.0")
        self.assertTrue(fits_scan(car))

    def test_rejects_rotated_vehicle_outside_scan(self):
        self.assertTrue(fits_scan(model()))
        self.assertFalse(fits_scan(place_car(model(), VehiclePlacement(0, 0, math.pi / 2))))
        self.assertFalse(fits_scan(place_car(model(), VehiclePlacement(2, 0))))

    def test_scale_boundaries(self):
        for scale in (.05, 10.):
            self.assertEqual(VehiclePlacement(scale=scale).scale, scale)
        for scale in (.049, 10.001):
            with self.assertRaises(ValueError):
                VehiclePlacement(scale=scale)

    def test_manifest_round_trip(self):
        placement = VehiclePlacement(.2, -.3, .4, .8)
        self.assertEqual(VehiclePlacement(**placement.as_dict()), placement)

    def test_invalid_values_rejected(self):
        for kwargs in ({"x": float("nan")}, {"scale": 0}, {"yaw": float("inf")}):
            with self.assertRaises(ValueError):
                VehiclePlacement(**kwargs)


if __name__ == "__main__":
    unittest.main()

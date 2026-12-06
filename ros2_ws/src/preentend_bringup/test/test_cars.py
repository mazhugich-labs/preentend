import tempfile
import unittest
from pathlib import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.scene_pb2 import Scene
from preentend_bringup.cars import GazeboCars


class FakeTransport:
    def __init__(self):
        self.names = []
        self.calls = []
        self.meshes = {}
        self.available = True
        self.accept = True

    def request(self, service, request, request_type, response_type, timeout):
        self.calls.append((service, request))
        if not self.available:
            return False, None
        if service.endswith('scene/info'):
            scene = Scene()
            for name in self.names:
                model = scene.model.add()
                model.name = name
                if name in self.meshes:
                    model.link.add().visual.add().geometry.mesh.filename = self.meshes[name]
            return True, scene
        return True, Boolean(data=self.accept)


class CarTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        for name in ('car_a', 'car_b'):
            path = Path(self.directory.name) / name
            path.mkdir()
            (path / 'model.sdf').write_text(
                f'<sdf><model><link><visual><geometry><mesh><uri>model://{name}/mesh.dae</uri>'
                '</mesh></geometry></visual></link></model></sdf>')
        self.transport = FakeTransport()
        self.cars = GazeboCars(self.directory.name, transport=self.transport)

    def test_create_checks_scene_and_disables_auto_renaming(self):
        self.assertEqual(self.cars.spawn('car_a'), 'gazebo_car')
        request = self.transport.calls[-1][1]
        self.assertEqual(request.name, 'gazebo_car')
        self.assertFalse(request.allow_renaming)
        self.assertTrue(request.sdf_filename.endswith('car_a/model.sdf'))

    def test_no_spawn_if_any_known_car_exists(self):
        for name in ('gazebo_car', 'gazebo_car_0', 'car_b', 'car_b_1'):
            self.transport.calls.clear()
            self.transport.names = [name]
            with self.assertRaisesRegex(RuntimeError, 'already in the scene'):
                self.cars.spawn('car_a')
            self.assertFalse(any(service.endswith('/create') for service, _ in self.transport.calls))

    def test_recognizes_a_car_spawned_under_a_custom_name(self):
        self.transport.names = ['custom_name']
        self.transport.meshes = {'custom_name': 'model://car_b/mesh.dae'}
        self.assertEqual(self.cars.scene_cars(), ['custom_name'])
        with self.assertRaisesRegex(RuntimeError, 'already in the scene'):
            self.cars.spawn('car_a')
        self.assertEqual(self.cars.remove('custom_name'), 'custom_name')

    def test_no_spawn_when_scene_cannot_be_checked(self):
        self.transport.available = False
        with self.assertRaisesRegex(RuntimeError, 'unavailable or timed out'):
            self.cars.spawn('car_a')
        self.assertEqual(len(self.transport.calls), 1)

    def test_remove_only_existing_recognized_car(self):
        self.transport.names = ['ground_plane', 'gazebo_car']
        with self.assertRaisesRegex(RuntimeError, 'no longer in the scene'):
            self.cars.remove('ground_plane')
        self.assertEqual(self.cars.remove('gazebo_car'), 'gazebo_car')
        request = self.transport.calls[-1][1]
        self.assertEqual(request.name, 'gazebo_car')
        self.assertEqual(request.type, request.MODEL)

    def test_failed_creation_is_reported(self):
        self.transport.accept = False
        with self.assertRaisesRegex(RuntimeError, 'rejected'):
            self.cars.spawn('car_a')


if __name__ == '__main__':
    unittest.main()

"""Gazebo scene queries and controlled vehicle creation/removal."""

from pathlib import Path
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node


ENTITY_NAME = 'gazebo_car'


def available_cars(models_dir):
    return sorted(item.name for item in Path(models_dir).iterdir()
                  if item.is_dir() and (item / 'model.sdf').is_file())


class GazeboCars:
    def __init__(self, models_dir, world='preentend_world', timeout_ms=3000, transport=None):
        self.models_dir = Path(models_dir)
        self.models = available_cars(self.models_dir)
        self.mesh_uris = set()
        for model in self.models:
            document = ET.parse(self.models_dir / model / 'model.sdf')
            for uri in document.findall('.//geometry/mesh/uri'):
                if uri.text and uri.text.strip():
                    self.mesh_uris.add(self._mesh_key(uri.text.strip()))
        self.world = world
        self.timeout_ms = timeout_ms
        self.transport = transport if transport is not None else Node()

    def _mesh_key(self, uri):
        parsed = urlparse(uri)
        if parsed.scheme == 'model':
            return str((self.models_dir / parsed.netloc / unquote(parsed.path).lstrip('/')).resolve())
        if parsed.scheme == 'file':
            return str(Path(unquote(parsed.path)).resolve())
        if not parsed.scheme and Path(uri).is_absolute():
            return str(Path(uri).resolve())
        return uri

    def _contains_car_mesh(self, model):
        for link in model.link:
            for visual in link.visual:
                filename = visual.geometry.mesh.filename
                if filename and self._mesh_key(filename) in self.mesh_uris:
                    return True
        return any(self._contains_car_mesh(child) for child in model.model)

    def _request(self, operation, request, request_type, response_type):
        service = f'/world/{self.world}/{operation}'
        success, response = self.transport.request(
            service, request, request_type, response_type, self.timeout_ms)
        if not success or response is None:
            raise RuntimeError(f'Gazebo service {service} is unavailable or timed out')
        return response

    def scene_cars(self):
        scene = self._request('scene/info', Empty(), Empty, Scene)
        recognized = set(self.models) | {ENTITY_NAME}
        def is_car(name):
            return any(name == base or (name.startswith(base + '_') and
                       name[len(base) + 1:].isdigit()) for base in recognized)
        return sorted(model.name for model in scene.model
                      if is_car(model.name) or self._contains_car_mesh(model))

    def spawn(self, model):
        if model not in self.models:
            raise ValueError(f'Unknown car model: {model}')
        present = self.scene_cars()
        if present:
            raise RuntimeError('A car is already in the scene: ' + ', '.join(present))
        request = EntityFactory()
        request.sdf_filename = str(self.models_dir / model / 'model.sdf')
        request.name = ENTITY_NAME
        request.allow_renaming = False
        request.pose.orientation.w = 1.0
        response = self._request('create', request, EntityFactory, Boolean)
        if not response.data:
            raise RuntimeError('Gazebo rejected the car creation request')
        return ENTITY_NAME

    def remove(self, entity_name):
        if entity_name not in self.scene_cars():
            raise RuntimeError('The selected car is no longer in the scene')
        request = Entity()
        request.name = entity_name
        request.type = Entity.MODEL
        response = self._request('remove', request, Entity, Boolean)
        if not response.data:
            raise RuntimeError('Gazebo rejected the car removal request')
        return entity_name

"""Program-level path families with shared endpoints and generated pattern-box frames."""
from abc import ABC, abstractmethod
from dataclasses import dataclass
import numpy as np
from .geometry import pattern_frame
from .patterns import Drawing, positive, resample


@dataclass
class PatternSpec:
    name: str
    origin: np.ndarray
    rotation: np.ndarray
    dimensions: np.ndarray
    box_center: np.ndarray
    drawing: Drawing
    projection: dict
    tool: dict
    metadata: dict
    projection_shift: float = 0.0


class PathFamily(ABC):
    api_version = 1

    @property
    @abstractmethod
    def pattern_count(self):
        """Number of source paths/pattern boxes, before projection splits."""

    @abstractmethod
    def build(self, center, axes, size, projection, tool):
        """Return PatternSpecs in execution order, expressed in the mesh's fixed frame."""


def from_entries(entries, center, axes, size):
    result = []
    for entry, drawing in entries:
        origin, rotation, dimensions, box_center = pattern_frame(center, axes, size, entry['face'], entry['box'])
        result.append(PatternSpec(entry['name'], origin, rotation, dimensions, box_center,
                                  drawing, entry['projection'], entry['tool'], {'face': entry['face']}))
    return result


class LongitudinalLine(Drawing):
    def __init__(self, point_spacing):
        self.point_spacing = point_spacing

    def draw(self, width, height, limit):
        return [resample([[-width/2, 0.], [width/2, 0.]], self.point_spacing, limit)]


def offsets(value, label):
    if not isinstance(value, dict) or set(value) != {'mid_plane_offset', 'ground_plane_offset'}:
        raise ValueError(label+' requires mid_plane_offset and ground_plane_offset')
    if any(isinstance(v, bool) or not np.isfinite(v) for v in value.values()):
        raise ValueError(label+' offsets must be finite metres')
    if value['mid_plane_offset'] < 0:
        raise ValueError(label+'.mid_plane_offset is a nonnegative distance; the other half is mirrored')
    return {key: float(item) for key, item in value.items()}


class MirroredLongitudinal(PathFamily):
    """Rotate drawing planes from horizontal (0) to the longitudinal mid-plane (pi/2).

    All roll variants share one source line per half. Program variants supply only
    hidden_paths; ray-origin clearance is separate from the source drawing frame.
    """
    def __init__(self, program_name, program_options, endpoints, point_spacing=0.025,
                 ground_plane_z=0.0, projection_clearance=0.1):
        if not isinstance(program_options, dict) or set(program_options) != {'hidden_paths'}:
            raise ValueError('A longitudinal program requires only hidden_paths')
        count = program_options['hidden_paths']
        if type(count) is not int or not 0 <= count <= 128:
            raise ValueError('hidden_paths must be an integer in [0,128]')
        if isinstance(ground_plane_z, bool) or not np.isfinite(ground_plane_z):
            raise ValueError('ground_plane_z must be a finite height in the mesh frame')
        self.program_name, self.hidden_paths = program_name, count
        self.endpoints = offsets(endpoints, 'endpoints')
        self.point_spacing = positive(point_spacing, 'point_spacing')
        self.clearance = positive(projection_clearance, 'projection_clearance')
        self.ground_plane_z = float(ground_plane_z)

    @property
    def pattern_count(self):
        return 2*(self.hidden_paths+2)

    def build(self, center, axes, size, projection, tool):
        if not np.allclose(axes[:, 2], [0., 0., 1.], atol=1e-7):
            raise ValueError('Ground-referenced paths require an upright fitted box; use yaw_pca or axis_aligned')
        signs = np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)])
        corners = signs*size/2
        result = []
        for side, sign in [('left', 1.), ('right', -1.)]:
            anchor_offsets = dict(self.endpoints)
            # The drawing line is fixed in the mesh frame. Roll changes the projection plane
            # about this longitudinal line, never its global endpoint positions.
            anchor = np.array([0., sign*anchor_offsets['mid_plane_offset'],
                               self.ground_plane_z+anchor_offsets['ground_plane_offset']-center[2]])
            origin = center+axes@anchor
            endpoints_local = np.array([anchor+[-size[0]/2,0.,0.], anchor+[size[0]/2,0.,0.]])
            endpoints = origin+np.array([[-size[0]/2,0.], [size[0]/2,0.]])@axes[:, :2].T
            for index in range(self.hidden_paths+2):
                fraction = index/(self.hidden_paths+1)
                angle = np.pi/2*fraction
                role = 'start' if index == 0 else 'end' if index == self.hidden_paths+1 else 'hidden'
                name = side+'_'+(role if role != 'hidden' else 'hidden_'+str(index))
                normal = np.array([0., sign*np.sin(angle), np.cos(angle)])
                x = np.array([1., 0., 0.])
                v = np.cross(normal, x)
                local_rotation = np.column_stack((x, v, normal))
                # Shift only along the casting ray. This preserves the configured source line's
                # projection while allowing anchors inside the fitted box or below the roof.
                support = (corners@normal).max()
                shift = max(0., support+self.clearance-np.dot(anchor, normal))
                casting_origin_local = anchor+shift*normal
                depth = np.dot(casting_origin_local, normal)-(corners@normal).min()+self.clearance
                height = 2*np.abs((corners-anchor)@v).max()+2*self.clearance
                dimensions = np.array([size[0], height, depth])
                rotation = axes@local_rotation
                box_center = center+axes@casting_origin_local-rotation[:, 2]*depth/2
                metadata = {'family': 'mirrored_longitudinal', 'program': self.program_name,
                            'side': side, 'role': role, 'path_index': index,
                            'angle_from_ground': float(angle), 'fitted_box_roll': float(-sign*angle),
                            'offsets': anchor_offsets, 'ground_plane_z': self.ground_plane_z,
                            'source_line_ground': [[float(x), float(sign*anchor_offsets['mid_plane_offset']),
                                                    anchor_offsets['ground_plane_offset']]
                                                   for x in (-size[0]/2, size[0]/2)],
                            'source_line_fitted': endpoints_local.tolist(),
                            'source_line': endpoints.tolist(), 'projection_shift': float(shift)}
                result.append(PatternSpec(name, origin, rotation, dimensions, box_center,
                    LongitudinalLine(self.point_spacing), dict(projection), dict(tool), metadata,
                    projection_shift=float(shift)))
        return result

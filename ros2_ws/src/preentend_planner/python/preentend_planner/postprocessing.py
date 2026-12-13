"""Replaceable postprocessors for independent projected drawing strokes."""
from abc import ABC, abstractmethod
import copy
import importlib
import numpy as np
from scipy.ndimage import gaussian_filter1d
from .patterns import positive


class PathPostprocessor(ABC):
    api_version = 1

    @abstractmethod
    def process(self, paths, axes, tool, settings, limit, check=lambda: None):
        """Return (path dictionaries, diagnostics); never join separate drawing strokes.

        Inputs carry mesh-component IDs and exact surface hits. Outputs supply finite
        Nx3 positions, unit tool_normals and associated measured surface_points/normals.
        The engine regenerates orientations and enforces the final waypoint budget.
        """


def load_postprocessor(config):
    if config is None:
        return None
    if not isinstance(config, dict) or set(config)-{'plugin', 'parameters'}:
        raise ValueError('postprocessing expects plugin and parameters')
    try:
        module, symbol = config['plugin'].split(':')
        plugin = getattr(importlib.import_module(module), symbol)
        if not issubclass(plugin, PathPostprocessor) or plugin.api_version != 1:
            raise TypeError('Expected PathPostprocessor API version 1')
        return plugin(**config.get('parameters', {}))
    except Exception as error:
        raise ValueError('Cannot load path postprocessor: '+str(error)) from error


class PlanarEnvelope(PathPostprocessor):
    """An outward, slope-limited profile rounded in the longitudinal ray plane.

    A sharp protrusion expands its influence along X rather than being averaged into
    the body. Short gaps may be inferred only on the same connected mesh component.
    Clearance is relative to the sampled projected profile, not the complete mesh.
    """

    def __init__(self, point_spacing=.02, max_slope=1., smoothing_distance=.08,
                 max_gap=.15, max_depth_jump=.8):
        self.spacing = positive(point_spacing, 'postprocessing.point_spacing')
        self.slope = positive(max_slope, 'postprocessing.max_slope')
        self.smoothing = positive(smoothing_distance, 'postprocessing.smoothing_distance')
        self.max_gap = positive(max_gap, 'postprocessing.max_gap')
        self.max_depth_jump = positive(max_depth_jump, 'postprocessing.max_depth_jump')

    def process(self, paths, axes, tool, settings, limit, check=lambda: None):
        stats = dict(method='planar_envelope', input_segments=len(paths), output_segments=0,
                     input_waypoints=sum(len(p['positions']) for p in paths), output_waypoints=0,
                     bridged_gaps=0, inferred_waypoints=0, max_displacement=0.)
        if not paths:
            return [], stats
        if tool['normal_constraint'] != 'ray_plane' or tool['offset_z'] < 0:
            raise ValueError('PlanarEnvelope requires ray_plane normals and nonnegative tool.offset_z')
        groups, current = [], []
        for path in paths:
            check()
            points = np.asarray(path['surface_points'])
            local = (points-points[0])@axes
            delta = np.diff(local[:, 0])
            if np.ptp(local[:, 1]) > 1e-6 or not (np.all(delta > 1e-9) or np.all(delta < -1e-9)):
                raise ValueError('PlanarEnvelope requires straight longitudinal source strokes')
            if current:
                previous = current[-1]
                gap = (points[0]-np.asarray(previous['surface_points'])[-1])@axes
                same_direction = np.sign(delta[0]) == np.sign(
                    (np.asarray(previous['surface_points'])[-1]-previous['surface_points'][0])@axes[:, 0])
                join = (same_direction and gap[0]*np.sign(delta[0]) > 1e-9 and
                        path['mesh_component'] == previous['mesh_component'] and
                        abs(gap[0]) <= self.max_gap and abs(gap[1]) <= 1e-6 and
                        abs(gap[2]) <= self.max_depth_jump)
                if not join:
                    groups.append(current)
                    current = []
                else:
                    stats['bridged_gaps'] += 1
            current.append(path)
        groups.append(current)
        result = []
        for group in groups:
            check()
            spacing = min(self.spacing, .9*settings['max_jump']/np.hypot(1., self.slope))
            output, displacement = self._envelope(group, axes, tool, spacing, limit, check)
            limit -= len(output['positions'])
            stats['output_waypoints'] += len(output['positions'])
            stats['inferred_waypoints'] += sum(output['inferred'])
            stats['max_displacement'] = max(stats['max_displacement'], displacement)
            result.append(output)
        stats['output_segments'] = len(result)
        return result, stats

    def _envelope(self, group, axes, tool, spacing, limit, check):
        surface = np.concatenate([p['surface_points'] for p in group])
        normals = np.concatenate([p['surface_normals'] for p in group])
        positions = np.concatenate([p['positions'] for p in group])
        source_segments = np.concatenate([np.full(len(p['positions']), p['segment_index'], dtype=int) for p in group])
        source_indices = np.concatenate([np.arange(len(p['positions'])) for p in group])
        origin = surface[0]
        local = (surface-origin)@axes
        reverse = local[-1, 0] < local[0, 0]
        order = np.argsort(local[:, 0], kind='stable')
        x, z = local[order, 0], local[order, 2]
        if np.any(np.diff(x) <= 1e-9):
            raise ValueError('PlanarEnvelope requires unique longitudinal surface samples')
        count_float = np.ceil((x[-1]-x[0])/spacing)+1
        if not np.isfinite(count_float) or count_float > limit:
            raise ValueError('Postprocessing exceeds max_waypoints; increase point_spacing')
        count = max(2, int(count_float))
        if count > limit:
            raise ValueError('Postprocessing exceeds max_waypoints')
        grid = np.linspace(x[0], x[-1], count)
        step = grid[1]-grid[0]
        # A slope-M cone with this height has distance >= standoff from each
        # supporting sample. Keep raw tool offsets as an additional lower bound.
        clearance = tool['offset_z']*np.hypot(1., self.slope)
        tool_local = (positions-origin)@axes
        lower = np.maximum(z+clearance, tool_local[order, 2])
        profile = np.interp(grid, x, lower)
        profile += max(0., float(np.max(lower-np.interp(x, grid, profile))))
        # The least slope-limited majorant of the sampled lower bound (two passes).
        for index in range(1, count):
            if index % 4096 == 0:
                check()
            profile[index] = max(profile[index], profile[index-1]-self.slope*step)
        for index in range(count-2, -1, -1):
            if index % 4096 == 0:
                check()
            profile[index] = max(profile[index], profile[index+1]-self.slope*step)
        check()
        sigma = min(self.smoothing/step, max(1., count/6))
        rounded = gaussian_filter1d(profile, sigma=sigma, mode='nearest', truncate=3.)
        # Lift the rounded curve instead of cutting through the protrusion.
        rounded += max(0., float(np.max(profile-rounded)))+self.slope*step
        derivative = np.gradient(rounded, grid)
        directions = np.column_stack((-derivative, np.zeros(count), np.ones(count)))@axes.T
        directions /= np.linalg.norm(directions, axis=1)[:, None]
        corrected = origin+np.column_stack((grid, np.zeros(count), rounded))@axes.T
        # Preserve actual mesh hits as support/provenance, rather than relabelling
        # the outward synthetic envelope as measured surface geometry.
        insertion = np.clip(np.searchsorted(x, grid), 0, len(x)-1)
        left = np.maximum(0, insertion-1)
        nearest = np.where(abs(x[left]-grid) <= abs(x[insertion]-grid), left, insertion)
        support = order[nearest]
        displacement = np.linalg.norm(corrected-positions[support], axis=1)
        output = copy.deepcopy(group[0])
        values = dict(positions=corrected, tool_normals=directions,
                      surface_points=surface[support], surface_normals=normals[support],
                      source_segment_indices=source_segments[support],
                      source_waypoint_indices=source_indices[support], inferred=displacement > 1e-6)
        for key, value in values.items():
            output[key] = (value[::-1] if reverse else value).tolist()
        output['postprocessed'] = True
        return output, float(displacement.max())

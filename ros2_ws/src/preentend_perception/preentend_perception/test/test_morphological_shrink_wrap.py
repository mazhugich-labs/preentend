"""Exercise the morphology plugin through the real reconstruction service."""

from collections import Counter

import numpy as np
import pytest

from algorithm_test_support import reconstruction
from reconstruction_helpers import read_mesh  # noqa: F401
from test_fuse_point_clouds_service import write_pcd
from test_cooperative_evolutions import sphere, assert_closed


PLUGIN = 'preentend_perception/MorphologicalShrinkWrap'


def parameters(**overrides):
    return {'algorithm_plugin': PLUGIN, 'algorithm.voxel_size': .1,
            'algorithm.topological_sphere_level': 5,
            'algorithm.projection_iterations': 5, **overrides}


def topology(points, triangles):
    edges = Counter()
    neighbors = [set() for _ in points]
    for triangle in triangles:
        for i in range(3):
            a, b = int(triangle[i]), int(triangle[(i+1) % 3])
            edges[tuple(sorted((a, b)))] += 1
            neighbors[a].add(b)
            neighbors[b].add(a)
    seen = {0}
    pending = [0]
    while pending:
        for v in neighbors[pending.pop()] - seen:
            seen.add(v)
            pending.append(v)
    assert len(seen) == len(points), 'Mesh must have a single component'
    assert set(edges.values()) == {2}
    return len(points) - len(edges) + len(triangles)


@pytest.mark.parametrize('defect', ['clean', 'missing_cap', 'internal_points'])
def test_wraps_sphere_and_removes_internal_geometry(reconstruction, defect):
    start, call, directory = reconstruction
    samples = sphere(320)
    if defect == 'missing_cap':
        samples = samples[samples[:, 2] < .85]
    if defect == 'internal_points':
        samples = np.vstack((samples, sphere(80)*.4))
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    original = (directory / 'fused.pcd').read_bytes()
    client, _ = start(**parameters())
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    assert PLUGIN in response.message and response.mesh_id == 'job_1/scan_1/mesh'
    points, triangles, header = read_mesh(directory / 'mesh.ply')
    volume = assert_closed(points, triangles)
    assert topology(points, triangles) == 2
    radial_error = np.abs(np.linalg.norm(points, axis=1) - 1.)
    assert radial_error.mean() < .12
    assert np.quantile(radial_error, .95) < .24
    assert 2.8 < volume < 5.2
    assert 'comment frame_id: base_link' in header
    assert (directory / 'fused.pcd').read_bytes() == original
    assert not list(directory.glob('.mesh-*'))


def torus():
    u, v = np.meshgrid(np.linspace(0, 2*np.pi, 40, endpoint=False),
                       np.linspace(0, 2*np.pi, 16, endpoint=False))
    return np.column_stack((((1.+.3*np.cos(v))*np.cos(u)).ravel(),
                            ((1.+.3*np.cos(v))*np.sin(u)).ravel(), (.3*np.sin(v)).ravel()))


@pytest.mark.parametrize('close_handle', [False, True])
def test_sphere_level_controls_torus_handle(reconstruction, close_handle):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', list(map(tuple, torus())))
    client, _ = start(**parameters(**{
        'algorithm.topological_sphere_level': 8 if close_handle else 0,
        'algorithm.require_genus_zero': close_handle}))
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert_closed(points, triangles)
    assert topology(points, triangles) == (2 if close_handle else 0)
    assert np.max(np.abs(points)) < 1.6


def test_scaled_translated_float64_input_with_automatic_voxels_and_remeshing(reconstruction):
    start, call, directory = reconstruction
    center = np.array([1000000., -2000000., 3000000.])
    samples = sphere(240)*.1 + center
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)), dtype, encoding='binary_compressed')
    client, _ = start(**parameters(**{'algorithm.voxel_size': 0.,
                                      'algorithm.grid_resolution': 32,
                                      'algorithm.remeshing_iterations': 1}))
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert_closed(points-center, triangles)
    assert topology(points, triangles) == 2
    assert np.abs(np.linalg.norm(points-center, axis=1)-.1).mean() < .015


def test_exact_winding_mode_and_request_reuses_new_input(reconstruction):
    start, call, directory = reconstruction
    samples = sphere(160)
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    client, _ = start(**parameters(**{'algorithm.winding_opening_angle': 0.}))
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    first, _, _ = read_mesh(directory / 'mesh.ply')
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples + [10., 0., 0.])))
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    second, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert np.allclose(second - [10., 0., 0.], first, atol=1e-5)
    assert topology(second, triangles) == 2


@pytest.mark.parametrize('failure', ['planar', 'too_few', 'grid_budget', 'vertex_budget',
                                     'insufficient_sphere_level', 'numeric_range', 'coordinate_range'])
def test_failures_preserve_previous_mesh(reconstruction, failure):
    start, call, directory = reconstruction
    samples = sphere(160)
    options = parameters()
    if failure == 'planar':
        samples[:, 2] = 0.
    elif failure == 'too_few':
        samples = samples[:3]
    elif failure == 'grid_budget':
        options['algorithm.max_grid_voxels'] = 1000
    elif failure == 'vertex_budget':
        options['algorithm.max_vertices'] = 32
    elif failure == 'insufficient_sphere_level':
        samples = torus()
        options['algorithm.topological_sphere_level'] = 0
    elif failure == 'numeric_range':
        options['algorithm.voxel_size'] = 1e300
    elif failure == 'coordinate_range':
        options['algorithm.voxel_size'] = 1e-20
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    (directory / 'mesh.ply').write_bytes(b'previous mesh')
    client, _ = start(**options)
    response = call(client, timeout_sec=90)
    assert not response.status and response.message and not response.mesh_id
    assert (directory / 'mesh.ply').read_bytes() == b'previous mesh'
    assert not list(directory.glob('.mesh-*'))


@pytest.mark.parametrize('options', [
    {'algorithm.voxel_size': -.1}, {'algorithm.voxel_size': float('nan')},
    {'algorithm.grid_resolution': 2}, {'algorithm.topological_sphere_level': -1},
    {'algorithm.winding_threshold': 1.}, {'algorithm.winding_opening_angle': .6},
    {'algorithm.projection_iterations': -1}, {'algorithm.projection_relaxation': 1.1},
    {'algorithm.smoothing_relaxation': -.1}, {'algorithm.projection_step_limit': 0.},
    {'algorithm.remeshing_iterations': -1}, {'algorithm.max_vertices': 10},
])
def test_rejects_bad_parameters_at_startup(reconstruction, options):
    start, _, _ = reconstruction
    _, process = start(**parameters(**options))
    assert process.wait(timeout=5) != 0
    output = process.communicate()[0]
    assert '[ERROR]' in output and 'surface_reconstruction_probe' in output
    assert 'Could not load library' not in output

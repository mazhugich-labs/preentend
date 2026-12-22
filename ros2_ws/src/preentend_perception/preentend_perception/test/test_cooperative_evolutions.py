"""Service-level geometric checks for the cooperative evolution plugin."""

from collections import Counter

import numpy as np
import pytest

from algorithm_test_support import reconstruction
from reconstruction_helpers import read_mesh  # noqa: F401
from test_fuse_point_clouds_service import write_pcd


PLUGIN = 'preentend_perception/CooperativeEvolutions'


def sphere(count=400):
    i = np.arange(count)
    z = 1. - 2. * (i + .5) / count
    angle = i * np.pi * (3. - np.sqrt(5.))
    radius = np.sqrt(1. - z*z)
    return np.column_stack((radius*np.cos(angle), radius*np.sin(angle), z))


def parameters(**overrides):
    return {'algorithm_plugin': PLUGIN, 'algorithm.epsilon_initial': .4,
            'algorithm.epsilon_min': .08, 'algorithm.min_edge_length': .22,
            'algorithm.normal_neighbors': 16, 'algorithm.target_neighbors': 6,
            'algorithm.convergence_tolerance': .05, **overrides}


def assert_closed(points, triangles):
    assert len(points) > 20 and len(triangles) > 20
    assert np.isfinite(points).all() and (triangles < len(points)).all()
    edges = Counter()
    oriented = Counter()
    for triangle in triangles:
        assert len(set(triangle)) == 3
        a, b, c = points[triangle]
        assert np.linalg.norm(np.cross(b-a, c-a)) > 1e-10
        for i in range(3):
            a, b = int(triangle[i]), int(triangle[(i+1) % 3])
            edges[tuple(sorted((a, b)))] += 1
            oriented[(a, b)] += 1
    assert set(edges.values()) == {2}
    assert all(oriented[(b, a)] == count for (a, b), count in oriented.items())
    volume = sum(np.dot(points[t[0]], np.cross(points[t[1]], points[t[2]]))
                 for t in triangles) / 6.
    assert volume > 0.
    return volume


@pytest.mark.parametrize('defect', ['clean', 'noisy_layers_and_hole'])
def test_reconstructs_sphere_without_input_normals(reconstruction, defect):
    start, call, directory = reconstruction
    samples = sphere()
    if defect == 'noisy_layers_and_hole':
        samples = samples[samples[:, 2] < .85]
        rng = np.random.default_rng(42)
        samples = np.vstack((samples * .97, samples * 1.03))
        samples += rng.normal(0., .008, samples.shape)
    center = np.array([.3, -.2, 1.5])
    samples += center
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    original = (directory / 'fused.pcd').read_bytes()
    client, _ = start(**parameters())
    result = call(client, timeout_sec=120)
    assert result.status, result.message
    assert result.mesh_id == 'job_1/scan_1/mesh' and 'CooperativeEvolutions' in result.message
    points, triangles, header = read_mesh(directory / 'mesh.ply')
    volume = assert_closed(points, triangles)
    radial_error = np.abs(np.linalg.norm(points - center, axis=1) - 1.)
    assert radial_error.mean() < .08
    assert np.quantile(radial_error, .95) < .16
    assert 3.2 < volume < 5.
    assert 'comment frame_id: base_link' in header
    assert (directory / 'fused.pcd').read_bytes() == original
    assert not list(directory.glob('.mesh-*'))


def test_explicit_seed_and_float64_scaled_translated_input(reconstruction):
    start, call, directory = reconstruction
    center = np.array([10., -4., 7.])
    samples = sphere(240) * .1 + center
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)), dtype, encoding='binary_compressed')
    client, _ = start(**parameters(**{
        'algorithm.seed_center': (center + [.01, 0., 0.]).tolist(), 'algorithm.seed_radius': .004,
        'algorithm.epsilon_initial': .04, 'algorithm.epsilon_min': .008,
        'algorithm.min_edge_length': .022}))
    result = call(client, timeout_sec=120)
    assert result.status, result.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert_closed(points, triangles)
    assert np.abs(np.linalg.norm(points-center, axis=1) - .1).mean() < .01


def test_automatic_lengths_on_ellipsoid(reconstruction):
    start, call, directory = reconstruction
    axes = np.array([1.2, .8, .6])
    write_pcd(directory / 'fused.pcd', list(map(tuple, sphere(500) * axes)))
    client, _ = start(algorithm_plugin=PLUGIN)
    result = call(client, timeout_sec=120)
    assert result.status, result.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    volume = assert_closed(points, triangles)
    assert np.abs(np.linalg.norm(points / axes, axis=1) - 1.).mean() < .1
    assert 1.8 < volume < 3.


@pytest.mark.parametrize('kind', ['planar', 'too_few', 'bad_seed', 'budget'])
def test_failures_preserve_previous_mesh(reconstruction, kind):
    start, call, directory = reconstruction
    samples = sphere(120)
    options = parameters()
    if kind == 'planar':
        samples[:, 2] = 0.
    elif kind == 'too_few':
        samples = samples[:5]
    elif kind == 'bad_seed':
        options['algorithm.seed_center'] = [10., 0., 0.]
    elif kind == 'budget':
        options['algorithm.max_outer_iterations'] = 1
        options['algorithm.max_inner_iterations'] = 1
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    (directory / 'mesh.ply').write_bytes(b'previous result')
    client, _ = start(**options)
    result = call(client)
    assert not result.status and result.message and not result.mesh_id
    assert (directory / 'mesh.ply').read_bytes() == b'previous result'
    assert not list(directory.glob('.mesh-*'))


@pytest.mark.parametrize('options', [
    {'algorithm.epsilon_decay': 1.}, {'algorithm.normal_distance_weight': 1.1},
    {'algorithm.epsilon_min': -.1}, {'algorithm.force_weight': 0.},
    {'algorithm.seed_center': [0., 1.]}, {'algorithm.normal_neighbors': 2},
    {'algorithm.max_vertices': 10}, {'algorithm.repulsion_factor': float('nan')},
])
def test_rejects_invalid_plugin_parameters(reconstruction, options):
    start, _, _ = reconstruction
    _, process = start(**parameters(**options))
    assert process.wait(timeout=5) != 0
    output = process.communicate()[0]
    assert '[ERROR]' in output and 'surface_reconstruction_probe' in output
    assert 'Could not load library' not in output

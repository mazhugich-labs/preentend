"""Geometric and service checks for external-only spherical grid contraction."""

from collections import Counter

import numpy as np
import pytest

from algorithm_test_support import reconstruction
from reconstruction_helpers import read_mesh  # noqa: F401
from test_cooperative_evolutions import sphere, assert_closed
from test_fuse_point_clouds_service import write_pcd


PLUGIN = 'preentend_perception/SphericalGridWrapping'


def parameters(**overrides):
    return {'algorithm_plugin': PLUGIN, 'algorithm.angular_resolution_deg': 12.,
            'algorithm.search_radius': .12, 'algorithm.contraction_step': .04,
            **overrides}


def edges(triangles):
    counts = Counter()
    for triangle in triangles:
        for i in range(3):
            counts[tuple(sorted((int(triangle[i]), int(triangle[(i+1) % 3]))))] += 1
    return counts


@pytest.mark.parametrize('internal_layer', [False, True])
def test_closed_outer_sphere_ignores_nested_internal_points(reconstruction, internal_layer):
    start, call, directory = reconstruction
    samples = sphere(1600)
    if internal_layer:
        samples = np.vstack((samples, sphere(400)*.5))
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    original = (directory / 'fused.pcd').read_bytes()
    client, _ = start(**parameters(**{'algorithm.require_closed': True}))
    response = call(client)
    assert response.status, response.message
    assert response.mesh_id == 'job_1/scan_1/mesh' and PLUGIN in response.message
    points, triangles, header = read_mesh(directory / 'mesh.ply')
    volume = assert_closed(points, triangles)
    assert set(edges(triangles).values()) == {2}
    assert len(points) - len(edges(triangles)) + len(triangles) == 2
    assert np.min(np.linalg.norm(points, axis=1)) > .97
    assert np.abs(np.linalg.norm(points, axis=1)-1.).mean() < .02
    assert 3.8 < volume < 4.3
    assert 'comment frame_id: base_link' in header
    assert (directory / 'fused.pcd').read_bytes() == original
    assert not list(directory.glob('.mesh-*'))


def test_automatic_spacing_and_default_grid_on_ellipsoid(reconstruction):
    start, call, directory = reconstruction
    axes = np.array([1.2, .8, .6])
    write_pcd(directory / 'fused.pcd', list(map(tuple, sphere(2000)*axes)))
    client, _ = start(algorithm_plugin=PLUGIN, **{'algorithm.require_closed': True})
    response = call(client)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert_closed(points, triangles)
    assert np.abs(np.linalg.norm(points/axes, axis=1)-1.).mean() < .05


def test_swept_search_selects_outermost_contact_with_large_contraction_step(reconstruction):
    start, call, directory = reconstruction
    samples = np.vstack((sphere(1600), sphere(400)*.5))
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    client, _ = start(**parameters(**{'algorithm.contraction_step': 10.,
                                      'algorithm.sphere_radius': 2.,
                                      'algorithm.angular_resolution_deg': 13.,
                                      'algorithm.require_closed': True}))
    response = call(client)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert_closed(points, triangles)
    assert np.min(np.linalg.norm(points, axis=1)) > .97
    # Nondividing angular spacing rounds to 14 latitude bands / 28 columns.
    assert len(points) == 13*28+2
    assert len(triangles) == 2*len(points)-4


def test_small_translated_float64_input_and_repeat_request(reconstruction):
    start, call, directory = reconstruction
    center = np.array([1000000., -2000000., 3000000.])
    samples = sphere(1000)*.1 + center
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)), dtype, encoding='binary_compressed')
    client, _ = start(**parameters(**{'algorithm.search_radius': .012,
                                      'algorithm.contraction_step': .004}))
    response = call(client)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert_closed(points-center, triangles)
    assert np.abs(np.linalg.norm(points-center, axis=1)-.1).mean() < .003
    samples += [10., 0., 0.]
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)), dtype)
    response = call(client)
    assert response.status, response.message
    newer, _, _ = read_mesh(directory / 'mesh.ply')
    assert np.allclose(newer-[10., 0., 0.], points, atol=1e-7)


def plate():
    x, y = np.meshgrid(np.linspace(-1., 1., 61), np.linspace(-1., 1., 61))
    return np.column_stack((x.ravel(), y.ravel(), np.ones(x.size)))


def test_external_open_plate_with_explicit_center(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', list(map(tuple, plate())))
    client, _ = start(**parameters(**{'algorithm.sphere_center': [0., 0., -3.],
                                      'algorithm.angular_resolution_deg': 5.,
                                      'algorithm.search_radius': .045,
                                      'algorithm.contraction_step': .02}))
    response = call(client)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert np.isfinite(points).all() and len(triangles) > 20
    counts = edges(triangles)
    assert set(counts.values()) == {1, 2}, 'Paper extracts an open external patch'
    assert np.abs(points[:, 2]-1.).mean() < .05
    normals = np.cross(points[triangles[:, 1]]-points[triangles[:, 0]],
                       points[triangles[:, 2]]-points[triangles[:, 0]])
    assert np.all(normals[:, 2] > 0.)


@pytest.mark.parametrize('delay', [0, 1000])
def test_neighbor_stop_prevents_descent_through_small_hole_to_internal_patch(reconstruction, delay):
    start, call, directory = reconstruction
    top = plate()
    top = top[np.linalg.norm(top[:, :2], axis=1) > .2]
    inner = plate()
    inner = inner[np.linalg.norm(inner[:, :2], axis=1) < .15]
    inner[:, 2] = 0.
    write_pcd(directory / 'fused.pcd', list(map(tuple, np.vstack((top, inner)))))
    client, _ = start(**parameters(**{'algorithm.sphere_center': [0., 0., -3.],
                                      'algorithm.angular_resolution_deg': 5.,
                                      'algorithm.search_radius': .045,
                                      'algorithm.contraction_step': .02,
                                      'algorithm.neighbor_stop_steps': delay}))
    response = call(client)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert len(triangles) > 20
    assert np.min(points[:, 2]) > .8 if delay == 0 else np.min(points[:, 2]) < .05


def test_signed_pca_offset_matches_explicit_plate_center(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', list(map(tuple, plate())))
    options = parameters(**{'algorithm.angular_resolution_deg': 5.,
                            'algorithm.search_radius': .045,
                            'algorithm.contraction_step': .02})
    client, _ = start(**options, **{'algorithm.center_offset': -4., 'algorithm.pca_axis': 0})
    result = call(client)
    assert result.status, result.message
    first, first_faces, _ = read_mesh(directory / 'mesh.ply')
    client, _ = start(**options, **{'algorithm.sphere_center': [0., 0., -3.]})
    result = call(client)
    assert result.status, result.message
    second, second_faces, _ = read_mesh(directory / 'mesh.ply')
    assert np.allclose(first, second, atol=1e-10)
    assert np.array_equal(first_faces, second_faces)


@pytest.mark.parametrize('largest_only', [False, True])
def test_can_keep_all_external_patches_or_largest_component(reconstruction, largest_only):
    start, call, directory = reconstruction
    def patch(x_low, x_high, y_low, y_high):
        x, y = np.meshgrid(np.linspace(x_low, x_high, 61), np.linspace(y_low, y_high, 61))
        return np.column_stack((x.ravel(), y.ravel(), np.ones(x.size)))
    samples = np.vstack((patch(-1.5, -.7, -.6, .6), patch(.9, 1.3, -.2, .2)))
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    client, _ = start(**parameters(**{'algorithm.sphere_center': [0., 0., -3.],
                                      'algorithm.angular_resolution_deg': 5.,
                                      'algorithm.search_radius': .04,
                                      'algorithm.keep_largest_component': largest_only}))
    result = call(client)
    assert result.status, result.message
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    assert len(triangles) > 10
    assert np.min(points[:, 0]) < -.7
    if largest_only:
        assert np.max(points[:, 0]) < 0.
    else:
        assert np.max(points[:, 0]) > .9


@pytest.mark.parametrize('failure', ['collinear', 'too_few', 'bad_radius', 'iteration_budget',
                                     'query_budget', 'require_closed', 'numeric_range'])
def test_failed_requests_preserve_previous_mesh(reconstruction, failure):
    start, call, directory = reconstruction
    samples = sphere(500)
    options = parameters()
    if failure == 'collinear':
        samples = np.column_stack((np.linspace(-1., 1., 50), np.zeros(50), np.zeros(50)))
    elif failure == 'too_few':
        samples = samples[:2]
    elif failure == 'bad_radius':
        options['algorithm.sphere_radius'] = .5
    elif failure == 'iteration_budget':
        options['algorithm.max_iterations'] = 1
    elif failure == 'query_budget':
        options['algorithm.max_queries'] = 1
    elif failure == 'require_closed':
        samples = plate()
        options.update({'algorithm.sphere_center': [0., 0., -3.], 'algorithm.require_closed': True})
    elif failure == 'numeric_range':
        options['algorithm.sphere_center'] = [1e300, 0., 0.]
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    (directory / 'mesh.ply').write_bytes(b'previous mesh')
    client, _ = start(**options)
    response = call(client)
    assert not response.status and response.message and not response.mesh_id
    assert (directory / 'mesh.ply').read_bytes() == b'previous mesh'
    assert not list(directory.glob('.mesh-*'))


@pytest.mark.parametrize('options', [
    {'algorithm.angular_resolution_deg': 0.}, {'algorithm.angular_resolution_deg': 100.},
    {'algorithm.angular_resolution_deg': float('nan')}, {'algorithm.search_radius': -.1},
    {'algorithm.contraction_step': -.1}, {'algorithm.sphere_center': [0., 1.]},
    {'algorithm.sphere_center': [0., 0., float('inf')]}, {'algorithm.pca_axis': 3},
    {'algorithm.sphere_center': [0., 0., 0.], 'algorithm.center_offset': 1.},
    {'algorithm.neighbor_stop_steps': -1}, {'algorithm.max_vertices': 10},
    {'algorithm.max_iterations': 0}, {'algorithm.max_queries': 0},
])
def test_rejects_bad_plugin_parameters_at_startup(reconstruction, options):
    start, _, _ = reconstruction
    _, process = start(**parameters(**options))
    assert process.wait(timeout=5) != 0
    output = process.communicate()[0]
    assert '[ERROR]' in output and 'surface_reconstruction_probe' in output
    assert 'Could not load library' not in output

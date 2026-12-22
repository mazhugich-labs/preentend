"""Exercise reconstruction libraries directly through a test-only probe."""

from collections import Counter
import numpy as np
import pytest
from algorithm_test_support import reconstruction
from reconstruction_helpers import read_mesh
from test_fuse_point_clouds_service import write_pcd

CUBE = [(x,y,z) for x in (0.,1.) for y in (0.,1.) for z in (0.,1.)]

def test_alpha_wrapping_produces_closed_triangle_mesh(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', CUBE)
    original = (directory / 'fused.pcd').read_bytes()
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert response.mesh_id == 'job_1/scan_1/mesh'
    assert 'CgalAlphaWrapping' in response.message and 'triangles' in response.message
    points, triangles, header = read_mesh(directory / 'mesh.ply')
    assert len(points) >= 4 and len(triangles) >= 4
    assert np.all(np.isfinite(points)) and np.all(triangles < len(points))
    assert 'comment frame_id: base_link' in header
    assert np.all(points.min(axis=0) < 0.) and np.all(points.max(axis=0) > 1.)
    edges = Counter()
    for triangle in triangles:
        assert len(set(triangle)) == 3
        for i in range(3):
            edges[tuple(sorted((int(triangle[i]), int(triangle[(i+1) % 3]))))] += 1
    assert set(edges.values()) == {2}, 'Closed triangle mesh must have two faces at every edge'
    assert (directory / 'fused.pcd').read_bytes() == original
    assert not list(directory.glob('.mesh-*'))


@pytest.mark.parametrize('encoding', ['binary', 'ascii', 'binary_compressed'])
def test_float64_nonfinite_filtering_and_pcd_formats(reconstruction, encoding):
    start, call, directory = reconstruction
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'fused.pcd', CUBE + [(float('nan'), 0., 0.)], dtype, encoding=encoding)
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert '8 finite points' in response.message
    assert len(read_mesh(directory / 'mesh.ply')[1]) > 0


def test_can_wrap_planar_points(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', [(0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (1., 1., 0.)])
    client, _ = start()
    response = call(client)
    assert response.status, response.message
    assert len(read_mesh(directory / 'mesh.ply')[1]) > 0


def test_rerun_uses_new_fused_cloud_and_replaces_mesh(reconstruction):
    start, call, directory = reconstruction
    write_pcd(directory / 'fused.pcd', CUBE)
    client, _ = start()
    assert call(client).status
    old_points, _, _ = read_mesh(directory / 'mesh.ply')
    write_pcd(directory / 'fused.pcd', [(x+10, y, z) for x, y, z in CUBE])
    response = call(client)
    assert response.status, response.message
    new_points, _, _ = read_mesh(directory / 'mesh.ply')
    assert new_points[:, 0].min() > old_points[:, 0].max()


@pytest.mark.parametrize('parameters', [
    {'algorithm_plugin': 'missing_package/MissingAlgorithm'},
    {'algorithm.alpha': 0.}, {'algorithm.alpha': -1.}, {'algorithm.alpha': float('nan')},
    {'algorithm.offset': 0.}, {'algorithm.offset': float('inf')},
])
def test_bad_plugin_or_configuration_fails_at_startup(reconstruction, parameters):
    start, _, _ = reconstruction
    _, process = start(**parameters)
    assert process.wait(timeout=5) != 0
    output = process.communicate()[0]
    if 'algorithm_plugin' in parameters:
        assert 'missing_package/MissingAlgorithm' in output
    else:
        assert 'positive finite' in output

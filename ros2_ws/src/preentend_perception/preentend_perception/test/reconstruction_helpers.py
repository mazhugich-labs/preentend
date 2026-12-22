"""Independent geometry readers and assertions for reconstruction tests."""

from collections import Counter
import numpy as np


def read_mesh(path):
    with path.open('rb') as mesh:
        header = []
        while True:
            line = mesh.readline().decode('ascii').strip()
            assert line, 'Incomplete PLY header'
            header.append(line)
            if line == 'end_header':
                break
        assert header[:2] == ['ply', 'format binary_little_endian 1.0']
        vertices = int(next(line.split()[-1] for line in header if line.startswith('element vertex ')))
        faces = int(next(line.split()[-1] for line in header if line.startswith('element face ')))
        points = np.frombuffer(mesh.read(vertices * 24), dtype='<f8').reshape(-1, 3)
        dtype = np.dtype([('count', 'u1'), ('indices', '<u4', (3,))])
        triangles = np.frombuffer(mesh.read(faces * 13), dtype=dtype)
        assert not mesh.read()
    assert len(points) == vertices and len(triangles) == faces
    assert np.all(triangles['count'] == 3)
    return points, triangles['indices'], header


def sphere(count=400):
    i = np.arange(count)
    z = 1. - 2. * (i + .5) / count
    angle = i * np.pi * (3. - np.sqrt(5.))
    radius = np.sqrt(1. - z*z)
    return np.column_stack((radius*np.cos(angle), radius*np.sin(angle), z))


def assert_closed_outward(points, triangles):
    assert len(points) > 3 and len(triangles) > 3
    assert np.all(np.isfinite(points)) and np.all(triangles < len(points))
    edges = Counter()
    directed = Counter()
    for triangle in triangles:
        assert len(set(triangle)) == 3
        for i in range(3):
            a, b = int(triangle[i]), int(triangle[(i+1) % 3])
            edges[tuple(sorted((a, b)))] += 1
            directed[a, b] += 1
    assert set(edges.values()) == {2}
    assert all(directed[a, b] == directed[b, a] for a, b in directed)
    centred = points - points.mean(axis=0)
    pa, pb, pc = (centred[triangles[:, i]] for i in range(3))
    assert np.all(np.linalg.norm(np.cross(pb-pa, pc-pa), axis=1) > 0.)
    volume = np.einsum('ij,ij->i', pa, np.cross(pb, pc)).sum() / 6
    assert volume > 0.
    return volume



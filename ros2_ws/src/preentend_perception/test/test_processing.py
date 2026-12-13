"""Geometry behavior, method swaps and stage contract tests."""
import copy
import json
from pathlib import Path
import struct
import tempfile

import numpy as np
import open3d as o3d
import pytest
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2, PointField
import yaml

from preentend_perception.cloud_io import cloud_view
from preentend_perception.processing.api import ProcessingState, StageContext
from preentend_perception.processing.engine import input_descriptors, load_pipeline, run_pipeline
from preentend_perception.processing.holes import PlanarHoleFill, _triangulate
from preentend_perception.processing.filters import CropBox
from preentend_perception.processing.io import read_pcd, save_cloud, to_geometry, to_message
from preentend_perception.processing.normals import HybridNormals, KNNNormals
from preentend_perception.processing.reconstruction import BallPivoting, Poisson
from preentend_perception.processing.sampling import UniformSample


CTX = StageContext(100000, 200000)


def sphere(n=1000):
    z = 1 - 2*(np.arange(n)+0.5)/n
    angle = np.arange(n)*np.pi*(3-np.sqrt(5))
    points = np.c_[np.sqrt(1-z*z)*np.cos(angle), np.sqrt(1-z*z)*np.sin(angle), z]
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
    cloud.paint_uniform_color([0.2, 0.4, 0.6])
    return cloud


def state(cloud):
    return ProcessingState(o3d.geometry.PointCloud(cloud), cloud, Header(frame_id='test_frame'))


@pytest.mark.parametrize('plugin', [HybridNormals(radius=0.25, max_neighbors=30), KNNNormals(neighbors=20)])
def test_normal_estimators_orient_sphere_outward(plugin):
    data = state(sphere())
    plugin.run(data, CTX)
    normals, points = np.asarray(data.cloud.normals), np.asarray(data.cloud.points)
    assert np.isfinite(normals).all()
    assert np.allclose(np.linalg.norm(normals, axis=1), 1.)
    assert np.mean(np.einsum('ij,ij->i', normals, points) > 0) > 0.99


@pytest.mark.parametrize('plugin', [BallPivoting(radii=[0.1, 0.15]),
                                    Poisson(depth=5, threads=2, density_quantile=0., max_source_distance=0.3)])
def test_reconstruction_methods_produce_finite_triangles(plugin):
    data = state(sphere())
    KNNNormals(neighbors=20).run(data, CTX)
    plugin.run(data, CTX)
    assert len(data.mesh.triangles) > 100
    assert np.isfinite(np.asarray(data.mesh.vertices)).all()
    assert np.max(np.linalg.norm(np.asarray(data.mesh.vertices), axis=1)) < 1.3


def annulus(nonplanar=False):
    angle = np.linspace(0, 2*np.pi, 16, endpoint=False)
    ring = np.c_[np.cos(angle), np.sin(angle), np.zeros(16)]
    inner = ring*0.1
    if nonplanar:
        inner[:, 2] = 0.04*np.sin(2*angle)
    vertices = np.vstack((ring*0.5, inner))
    triangles = []
    for i in range(16):
        j = (i+1) % 16
        triangles += [[i, j, 16+j], [i, 16+j, 16+i]]
    return o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(vertices),
                                    o3d.utility.Vector3iVector(triangles))


def test_hole_fill_closes_only_small_planar_loop_and_retains_winding():
    data = state(sphere())
    data.mesh = annulus()
    before = len(data.mesh.triangles)
    stats = PlanarHoleFill(max_diameter=0.25).run(data, CTX)
    assert stats['filled_holes'] == 1
    assert stats['skipped_size'] == 1
    assert len(data.mesh.triangles) == before+14
    assert data.patch_triangles.sum() == 14
    data.mesh.compute_triangle_normals()
    assert (np.asarray(data.mesh.triangle_normals)[:, 2] > 0.99).all()
    assert data.mesh.is_edge_manifold(allow_boundary_edges=True)


def test_hole_fill_rejects_nonplanar_boundary():
    data = state(sphere())
    data.mesh = annulus(nonplanar=True)
    stats = PlanarHoleFill(max_diameter=0.25, planarity_tolerance=0.001).run(data, CTX)
    assert stats['filled_holes'] == 0
    assert stats['skipped_nonplanar'] == 1


def test_mesh_sampling_is_reproducible_and_bounded():
    first, second = state(sphere()), state(sphere())
    for data in (first, second):
        data.mesh = annulus()
        PlanarHoleFill(max_diameter=0.25).run(data, CTX)
        UniformSample(spacing=0.03, seed=3).run(data, CTX)
    assert np.array_equal(np.asarray(first.cloud.points), np.asarray(second.cloud.points))
    assert first.metadata['sample_patch_mask'].any()
    assert np.isfinite(np.asarray(first.cloud.normals)).all()
    with pytest.raises(ValueError, match='max_output_points'):
        UniformSample(spacing=0.001).run(first, StageContext(100, 100000))


def test_pointcloud_io_preserves_padded_big_endian_color_and_skips_nan():
    fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
    values = [(1., 2., 3., 0x123456), (float('nan'), 0., 0., 0),
              (4., 5., 6., 0xabcdef), (7., 8., 9., 0x987654)]
    rows = [b''.join(struct.pack('>fffI', *p) for p in values[i:i+2])+b'PAD!' for i in (0, 2)]
    source = PointCloud2(header=Header(frame_id='test_frame'), height=2, width=2, fields=fields,
                         point_step=16, row_step=36, is_bigendian=True, data=b''.join(rows))
    geometry = to_geometry(source)
    assert len(geometry.points) == 3
    message = to_message(geometry, source.header, np.zeros(3))
    view = cloud_view(message)
    assert list(view['rgb'].copy().view('<u4').flat) == [0x123456, 0xabcdef, 0x987654]
    with tempfile.TemporaryDirectory() as directory:
        file = Path(directory)/'roundtrip.pcd'
        save_cloud(file, geometry, source.header)
        restored = read_pcd(file, source.header)
        assert np.allclose(np.asarray(to_geometry(restored).points), np.asarray(geometry.points))
    assert bytes(source.data) == b''.join(rows)


def test_configuration_swaps_plugins_and_rejects_unknown_settings(tmp_path):
    config = {'version': 1, 'stages': [{'name': 'normals',
               'plugin': 'preentend_perception.processing.normals:KNNNormals', 'parameters': {'neighbors': 10}}]}
    path = tmp_path/'pipeline.yaml'
    path.write_text(yaml.safe_dump(config))
    _, stages = load_pipeline(path)
    assert isinstance(stages[0][1], KNNNormals)
    config['stages'][0]['parameters']['typo'] = 1
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='Cannot load stage normals'):
        load_pipeline(path)
    config['stages'][0]['parameters'].pop('typo')
    config['stages'].append(copy.deepcopy(config['stages'][0]))
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='unique'):
        load_pipeline(path)


def test_external_plugin_is_imported_without_a_builtin_registry(tmp_path, monkeypatch):
    (tmp_path/'external_stage.py').write_text(
        'from preentend_perception.processing.api import Stage\n'
        'class Custom(Stage):\n'
        ' def __init__(self, value=1): self.value=value\n'
        ' def run(self, state, context): return {"custom_value": self.value}\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    path = tmp_path/'plugin.yaml'
    path.write_text(yaml.safe_dump({'version': 1, 'stages': [{'name': 'custom',
        'plugin': 'external_stage:Custom', 'parameters': {'value': 7}}]}))
    _, stages = load_pipeline(path)
    assert stages[0][1].run(state(sphere()), CTX)['custom_value'] == 7


def test_engine_records_failure_when_stage_requirements_are_missing(tmp_path):
    file = tmp_path/'input.pcd'
    save_cloud(file, sphere(), Header(frame_id='test_frame'))
    config = tmp_path/'bad_order.yaml'
    config.write_text(yaml.safe_dump({'version': 1, 'stages': [{'name': 'surface',
        'plugin': 'preentend_perception.processing.reconstruction:BallPivoting'}]}))
    output = tmp_path/'result'
    output.mkdir()
    with pytest.raises(RuntimeError, match='requires estimated'):
        run_pipeline(config, [{'path': str(file), 'frame': 'test_frame'}], output)
    assert json.loads((output/'manifest.json').read_text())['status'] == 'failed'
    assert not (output/'processed.pcd').exists()


def test_scan_inputs_only_include_completed_averages_and_keep_recorded_roi(tmp_path):
    manifest = {'completed_targets': 1, 'config': {'containment_bbox': {'enabled': False}},
                'stages': [{'kind': 'average', 'target_index': 0, 'file': 'stage_1_t1.pcd', 'frame_id': 'world'},
                           {'kind': 'fusion', 'target_index': 0, 'file': 'stage_1.pcd', 'frame_id': 'world'},
                           {'kind': 'average', 'target_index': 1, 'file': 'stage_2_t1.pcd', 'frame_id': 'world'}]}
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    descriptors, roi = input_descriptors(scan_directory=tmp_path)
    assert [Path(item['path']).name for item in descriptors] == ['stage_1_t1.pcd']
    assert roi == {'enabled': False}
    with pytest.raises(ValueError, match='exactly one'):
        input_descriptors(scan_directory=tmp_path, cloud_paths=['a.pcd'])


def test_crop_box_invalidates_old_geometry_and_preserves_measured_reference():
    data = state(sphere())
    KNNNormals(neighbors=20).run(data, CTX)
    data.mesh = annulus()
    data.metadata['sample_patch_mask'] = np.ones(1000, dtype=bool)
    CropBox(origin=[0.5, 0., 0.], size=[1., 2.2, 2.2], frame='test_frame').run(data, CTX)
    assert len(data.measured.points) == 1000
    assert 400 < len(data.cloud.points) < 600
    assert not data.cloud.has_normals()
    assert data.mesh is None and 'sample_patch_mask' not in data.metadata
    with pytest.raises(ValueError, match='frame'):
        CropBox(origin=[0., 0., 0.], size=[2., 2., 2.], frame='wrong').run(data, CTX)


def test_ear_clipping_rejects_crossed_loop_and_handles_concave_loop():
    crossed = np.array([[-1., -1.], [1., 1.], [-1., 1.], [1., -0.5], [1., -1.]])
    assert _triangulate(crossed) == []
    concave = np.array([[0., 0.], [2., 0.], [2., 1.], [1., 1.], [1., 2.], [0., 2.]])
    triangles = _triangulate(concave)
    assert len(triangles) == 4
    area = sum(abs(np.linalg.det(np.stack([concave[t[1]]-concave[t[0]],
                                          concave[t[2]]-concave[t[0]]])))/2 for t in triangles)
    assert area == pytest.approx(3.)

"""Exercise the complete reconstruction pipeline through its only ROS endpoint."""

import numpy as np
import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from pathlib import Path

from surface_reconstruction_test_support import reconstruction_service
from reconstruction_helpers import sphere
from test_fuse_point_clouds_service import write_pcd
from reconstruction_helpers import read_mesh
from reconstruction_helpers import assert_closed_outward


def test_install_exposes_only_the_combined_reconstruction_api():
    share = Path(get_package_share_directory('preentend_perception'))
    executables = Path(get_package_prefix('preentend_perception')) / 'lib/preentend_perception'
    assert (share / 'srv/SurfaceReconstruction.srv').is_file()
    assert (executables / 'surface_reconstruction_service').is_file()
    for service in ('PointCloudToMesh', 'ReconstructSurface', 'MeshToSdf', 'SmoothCurvature', 'SdfToMesh'):
        assert not (share / 'srv' / (service + '.srv')).exists()
    for name in ('point_cloud_to_mesh', 'reconstruct_surface', 'mesh_to_sdf', 'curvature_smoothing', 'sdf_to_mesh'):
        assert not (executables / (name + '_service')).exists()
        assert not (share / 'launch' / (name + '_service.launch.py')).exists()


def test_bundled_pipeline_config_runs_without_other_configs(reconstruction_service):
    start, call, _, directory = reconstruction_service
    share = Path(get_package_share_directory('preentend_perception'))
    config = yaml.safe_load((share / 'config' / 'surface_reconstruction.yaml').read_text())
    values = config['surface_reconstruction_service']['ros__parameters']
    values.pop('jobs_folder')  # Always use the fixture's isolated temporary jobs folder.

    def flatten(mapping, prefix=''):
        result = {}
        for key, value in mapping.items():
            name = prefix + key
            if isinstance(value, dict):
                result.update(flatten(value, name + '.'))
            else:
                result[name] = value
        return result

    samples = sphere(320) * [2., 1., .8]
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    client, _ = start(**flatten(values))
    response = call(client, timeout_sec=120)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / values['output_filename'])
    volume = assert_closed_outward(points, triangles)
    assert 4. < volume < 9.
    assert not list(directory.glob('.surface-reconstruction-*'))


@pytest.mark.parametrize('algorithm,encoding', [
    ('mean_curvature', 'binary'), ('laplacian', 'ascii'), ('gaussian', 'binary_compressed')])
def test_complete_pipeline_preserves_input_and_unrelated_files(reconstruction_service, algorithm, encoding):
    start, call, _, directory = reconstruction_service
    samples = sphere(240)
    samples = np.vstack((samples, [np.nan, 0., 0.]))
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)), encoding=encoding)
    original = (directory / 'fused.pcd').read_bytes()
    existing = ['unrelated.ply', 'notes.txt']
    for name in existing:
        (directory / name).write_bytes(b'unrelated existing artifact')
    client, _ = start(**{'smoothing.algorithm': algorithm})
    probe = rclpy.create_node('check_no_standalone_processing_servers')
    try:
        endpoints = {name for name, _ in probe.get_service_names_and_types()}
        assert not endpoints.intersection({'/reconstruct_surface', '/mesh_to_sdf', '/smooth_curvature', '/sdf_to_mesh'})
    finally:
        probe.destroy_node()
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    assert response.mesh_id == 'job_1/scan_1/mesh'
    assert 'MorphologicalShrinkWrap' in response.message and algorithm in response.message
    points, triangles, header = read_mesh(directory / 'mesh.ply')
    volume = assert_closed_outward(points, triangles)
    assert 2.5 < volume < 5.
    assert np.abs(np.linalg.norm(points, axis=1)-1.).mean() < .15
    assert 'comment frame_id: base_link' in header
    assert 'comment source_cloud: job_1/scan_1/fused' in header
    assert (directory / 'fused.pcd').read_bytes() == original
    assert all((directory / name).read_bytes() == b'unrelated existing artifact' for name in existing)
    assert not list(directory.glob('.surface-reconstruction-*'))


def test_smoothing_configuration_changes_the_final_surface(reconstruction_service):
    start, call, _, directory = reconstruction_service
    write_pcd(directory / 'fused.pcd', list(map(tuple, sphere(200))))
    light, _ = start(**{'smoothing.iterations': 1})
    assert call(light, timeout_sec=90).status
    points, triangles, _ = read_mesh(directory / 'mesh.ply')
    light_volume = assert_closed_outward(points, triangles)
    stronger, _ = start(**{'smoothing.iterations': 8, 'output_filename': 'smoothed.ply'})
    response = call(stronger, timeout_sec=90)
    assert response.status, response.message
    points, triangles, _ = read_mesh(directory / 'smoothed.ply')
    assert assert_closed_outward(points, triangles) < light_volume


def test_scaled_translated_float64_input_and_custom_output(reconstruction_service):
    start, call, _, directory = reconstruction_service
    centre = np.array([1000000., -2000000., 3000000.])
    samples = sphere(240)*.1 + centre
    dtype = np.dtype([(name, '<f8') for name in ('x', 'y', 'z')])
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)), dtype, encoding='binary_compressed', frame='')
    client, _ = start(**{
        'output_filename': 'processed.ply', 'morphological.voxel_size': .01, 'sdf.voxel_size': .01})
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    assert response.mesh_id == 'job_1/scan_1/processed'
    points, triangles, header = read_mesh(directory / 'processed.ply')
    assert_closed_outward(points, triangles)
    assert np.abs(np.linalg.norm(points-centre, axis=1)-.1).mean() < .015
    assert not any(line.startswith('comment frame_id:') for line in header)
    assert not (directory / 'mesh.ply').exists()


def test_reloads_input_and_rejects_silent_parameter_updates(reconstruction_service):
    start, call, update, directory = reconstruction_service
    samples = sphere(160)
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples)))
    client, _ = start()
    assert call(client, timeout_sec=90).status
    first, _, _ = read_mesh(directory / 'mesh.ply')
    for values in ({'morphological.voxel_size': .2}, {'sdf.voxel_size': .2},
                   {'smoothing.iterations': 10}, {'meshing.adaptivity': .5},
                   {'jobs_folder': '/tmp/other'}, {'output_filename': 'changed.ply'}):
        assert not update(client, **values).successful
    write_pcd(directory / 'fused.pcd', list(map(tuple, samples + [4., 0., 0.])))
    response = call(client, timeout_sec=90)
    assert response.status, response.message
    second, triangles, _ = read_mesh(directory / 'mesh.ply')
    np.testing.assert_allclose(second - [4., 0., 0.], first, atol=2e-6)
    assert_closed_outward(second, triangles)


@pytest.mark.parametrize('kind', ['missing', 'corrupt', 'nonfinite', 'planar', 'too_few',
                                  'sdf_range', 'smoothing_budget', 'input_symlink', 'scan_symlink',
                                  'output_symlink', 'output_directory'])
def test_failures_preserve_previous_mesh_and_remove_work_files(reconstruction_service, tmp_path, kind):
    start, call, _, directory = reconstruction_service
    directory.mkdir(parents=True)
    source = directory / 'fused.pcd'
    output = directory / 'mesh.ply'
    output.write_bytes(b'previous completed mesh')
    samples = sphere(160)
    if kind == 'planar':
        samples[:, 2] = 0.
    elif kind == 'too_few':
        samples = samples[:3]
    elif kind == 'nonfinite':
        samples[:] = np.nan
    if kind == 'corrupt':
        source.write_text('invalid PCD')
    elif kind != 'missing':
        write_pcd(source, list(map(tuple, samples)))
    options = {}
    if kind == 'sdf_range':
        options['sdf.voxel_size'] = 1e-12
    elif kind == 'smoothing_budget':
        options['max_active_voxels'] = 1
    elif kind == 'input_symlink':
        outside = tmp_path / 'outside.pcd'
        source.rename(outside)
        source.symlink_to(outside)
    elif kind == 'scan_symlink':
        outside = tmp_path / 'outside'
        directory.rename(outside)
        directory.symlink_to(outside, target_is_directory=True)
    elif kind == 'output_symlink':
        outside = tmp_path / 'outside.ply'
        output.rename(outside)
        output.symlink_to(outside)
    elif kind == 'output_directory':
        output.unlink()
        output.mkdir()
    client, _ = start(**options)
    response = call(client, timeout_sec=90)
    assert not response.status and response.message and not response.mesh_id
    if kind == 'sdf_range':
        assert response.message.startswith('Signed distance conversion:')
    elif kind == 'smoothing_budget':
        assert response.message.startswith('Curvature smoothing:')
    if kind == 'output_directory':
        assert output.is_dir()
    else:
        assert output.read_bytes() == b'previous completed mesh'
    assert not list(directory.glob('.surface-reconstruction-*'))


@pytest.mark.parametrize('field,value', [('job_id', '..'), ('scan_id', '../escape'),
                                        ('scan_id', ''), ('job_id', '/absolute')])
def test_rejects_invalid_identifiers(reconstruction_service, field, value):
    start, call, _, directory = reconstruction_service
    client, _ = start()
    response = call(client, **{field: value})
    assert not response.status and response.message and not response.mesh_id and not directory.exists()


@pytest.mark.parametrize('options', [
    {'output_filename': '../mesh.ply'}, {'output_filename': 'mesh.vdb'},
    {'morphological.voxel_size': -.1}, {'sdf.voxel_size': 0.}, {'sdf.voxel_size': float('nan')},
    {'sdf.interior_band_width': 2.}, {'smoothing.algorithm': 'unknown'},
    {'smoothing.iterations': 0}, {'smoothing.kernel_width': 9},
    {'smoothing.algorithm': 'gaussian', 'smoothing.kernel_width': 3},
    {'meshing.isovalue': 1.}, {'meshing.adaptivity': -.1}, {'max_active_voxels': 0},
])
def test_rejects_invalid_configurations(reconstruction_service, options):
    start, _, _, _ = reconstruction_service
    _, process = start(**options)
    assert process.wait(timeout=5) != 0
    assert '[ERROR]' in process.communicate()[0]

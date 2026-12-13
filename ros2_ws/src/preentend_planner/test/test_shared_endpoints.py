"""Endpoint configuration, internal gap preservation, cancellation and clearance failures."""
import copy
import numpy as np
import pytest
from preentend_planner.endpoints import align_shared_endpoints, endpoint_settings
from preentend_planner.families import MirroredLongitudinal


def fixture():
    specs = MirroredLongitudinal('test',{'hidden_paths':1},
        {'mid_plane_offset':.6,'ground_plane_offset':.7},ground_plane_z=-.5).build(
        np.zeros(3),np.eye(3),np.array([4.,2.,1.]),
        {'max_jump':.15,'max_normal_angle':1.047},
        {'normal_constraint':'ray_plane','offset_z':.1,'orientation':'surface_normal','roll':0.})
    points = np.column_stack((np.linspace(-1.9,1.9,50),np.full(50,.6),np.full(50,.7)))
    path = dict(pattern=specs[0].name,stroke_index=0,segment_index=0,positions=points.tolist(),
                tool_normals=np.tile([0.,0.,1.],(50,1)).tolist(),
                surface_points=(points-[0.,0.,.1]).tolist(),surface_normals=np.tile([0.,0.,1.],(50,1)).tolist())
    return specs,[path]


class FreeSpace:
    def distances(self, points, check):
        check()
        return np.ones(len(points))


@pytest.mark.parametrize('value', [False,{'extension':.05},{'clearance':0.},
                                   {'point_spacing':float('nan')},{'extension':True},{'unknown':1}])
def test_invalid_endpoint_settings(value):
    with pytest.raises(ValueError):
        endpoint_settings(value)


def test_unresolved_interior_gaps_are_preserved():
    specs, paths = fixture()
    original = paths[0]
    paths = [copy.deepcopy(original),copy.deepcopy(original)]
    for key in ('positions','surface_points','surface_normals','tool_normals'):
        paths[0][key] = paths[0][key][:20]
        paths[1][key] = paths[1][key][30:]
    paths[1]['segment_index'] = 1
    before = copy.deepcopy(paths)
    output, report = align_shared_endpoints(paths,specs,{},FreeSpace(),2000)
    assert paths == before and len(output)==2
    assert output[0]['positions'][0] == report['sides']['left']['start']
    assert output[1]['positions'][-1] == report['sides']['left']['end']
    assert np.allclose(output[0]['positions'][-1],paths[0]['positions'][-1])
    assert np.allclose(output[1]['positions'][0],paths[1]['positions'][0])
    assert not output[0]['shared_end'] and not output[1]['shared_start']


def test_clearance_failure_budget_and_cancellation():
    specs, paths = fixture()
    class Blocked:
        def distances(self,points,check):
            return np.zeros(len(points))
    with pytest.raises(ValueError,match='mesh clearance'):
        align_shared_endpoints(paths,specs,{},Blocked(),10000)
    with pytest.raises(ValueError,match='max_waypoints'):
        align_shared_endpoints(paths,specs,{},FreeSpace(),10)
    def cancel():
        raise InterruptedError('cancel')
    with pytest.raises(InterruptedError):
        align_shared_endpoints(paths,specs,{},FreeSpace(),1000,cancel)


def test_none_disables_alignment():
    specs, paths = fixture()
    output, report = align_shared_endpoints(paths,specs,None,FreeSpace(),1000)
    assert output is paths and report is None

"""Selection of the newest successful mesh-bearing scan for the Planning button."""
import json
import os
from preentend_bringup.scan_sources import completed_mesh_scan, latest_completed_scan, latest_completed_plan


def scan(root,name,stamp,status='succeeded',processing='succeeded',mesh=True):
    directory = root/name
    directory.mkdir()
    if mesh:
        (directory/'surface.ply').write_text('test mesh')
    path = directory/'manifest.json'
    path.write_text(json.dumps({'status':status,'post_processing':{'status':processing,'mesh_path':'surface.ply'}}))
    os.utime(path,ns=(stamp,stamp))
    return directory


def test_selects_latest_valid_scan_and_skips_failed_partial_or_missing_mesh(tmp_path):
    scan(tmp_path,'scan_old',1000)
    expected=scan(tmp_path,'scan_new',2000)
    scan(tmp_path,'scan_failed',3000,status='aborted')
    scan(tmp_path,'scan_partial',4000,processing='running')
    scan(tmp_path,'scan_missing_mesh',5000,mesh=False)
    assert latest_completed_scan(tmp_path)==str(expected)


def test_missing_directory_and_corrupt_manifest_are_ignored(tmp_path):
    path=scan(tmp_path,'scan_bad',1000)
    (path/'manifest.json').write_text('{')
    assert not completed_mesh_scan(path)
    assert latest_completed_scan(tmp_path)==''
    assert latest_completed_scan(tmp_path/'missing')==''


def test_success_without_post_processing_is_not_a_planning_input(tmp_path):
    path=scan(tmp_path,'scan_raw',1000)
    (path/'manifest.json').write_text(json.dumps({'status':'succeeded'}))
    assert not completed_mesh_scan(path)


def test_remembers_successful_panel_scan_outside_the_default_root(tmp_path):
    root=tmp_path/'root'
    root.mkdir()
    external=scan(tmp_path,'external_scan',1000)
    assert latest_completed_scan(root,str(external))==str(external)


def test_latest_successful_plan_skips_failed_and_filters_program(tmp_path):
    for name,status,program,stamp in [('old','succeeded','quick_rinse',100),
                                      ('new','succeeded','other',200),('failed','failed','quick_rinse',300)]:
        directory=tmp_path/'trajectories'/('plan_'+name); directory.mkdir(parents=True)
        path=directory/'trajectories.json'; path.write_text('{}'); os.utime(path,ns=(stamp,stamp))
        (directory/'manifest.json').write_text(json.dumps({'status':status,'config':{'program':program}}))
    assert latest_completed_plan(tmp_path).endswith('plan_new/trajectories.json')
    assert latest_completed_plan(tmp_path,'quick_rinse').endswith('plan_old/trajectories.json')

"""Exercise session transaction boundaries without moving a robot."""
import importlib.machinery
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import threading

import numpy as np
from preentend_perception.srv import StartSession, FinalizeScan, DiscardSession

loader = importlib.machinery.SourceFileLoader(
    'pipeline', str(Path(__file__).parents[1] / 'scripts' / 'perception_pipeline'))
spec = importlib.util.spec_from_loader(loader.name, loader)
module = importlib.util.module_from_spec(spec)
loader.exec_module(module)


def test_session_commit_and_discard():
    obj = SimpleNamespace(busy=threading.Lock(), session_id=None, session_points={},
                          settled_viewpoint=None, settled_time=None,
                          pose_names=['one', 'two'], accumulated=[])
    obj.check_session = lambda sid: module.ScanAction.check_session(obj, sid)
    calls = []
    obj.make_cloud = lambda points, accumulate: calls.append((list(points), accumulate)) or FinalizeScan.Response().cloud
    obj.scan_publisher = SimpleNamespace(publish=lambda cloud: None)
    start = module.ScanAction.start_session(obj, StartSession.Request(), StartSession.Response())
    assert start.success and start.session_id
    assert not module.ScanAction.start_session(obj, StartSession.Request(), StartSession.Response()).success
    req = FinalizeScan.Request(session_id=start.session_id, accumulate=True)
    obj.session_points['one'] = np.ones((1, 3))
    incomplete = module.ScanAction.finalize_session(obj, req, FinalizeScan.Response())
    assert not incomplete.success and 'two' in incomplete.message
    assert obj.session_id == start.session_id and not calls
    obj.session_points['two'] = np.zeros((1, 3))
    result = module.ScanAction.finalize_session(obj, req, FinalizeScan.Response())
    assert result.success and len(calls) == 1 and calls[0][1]
    assert obj.session_id is None
    assert not module.ScanAction.finalize_session(obj, req, FinalizeScan.Response()).success
    next_session = module.ScanAction.start_session(obj, StartSession.Request(), StartSession.Response())
    bad = module.ScanAction.discard_session(obj, DiscardSession.Request(session_id=start.session_id), DiscardSession.Response())
    assert not bad.success and obj.session_id == next_session.session_id
    discarded = module.ScanAction.discard_session(obj, DiscardSession.Request(session_id=next_session.session_id), DiscardSession.Response())
    assert discarded.success and obj.session_id is None

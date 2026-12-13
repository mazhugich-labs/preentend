"""Locate a usable completed scan without choosing partial or failed acquisitions."""
import json
from pathlib import Path


def completed_mesh_scan(directory):
    directory = Path(directory).expanduser().resolve()
    try:
        manifest = json.loads((directory/'manifest.json').read_text())
        processed = manifest.get('post_processing', {})
        if manifest.get('status') != 'succeeded' or processed.get('status') != 'succeeded':
            return False
        mesh = processed.get('mesh_path')
        if not isinstance(mesh, str) or not mesh:
            return False
        path = Path(mesh).expanduser()
        return (path if path.is_absolute() else directory/path).is_file()
    except (OSError, ValueError, TypeError, AttributeError):
        return False


def latest_completed_scan(root, extra_directory=''):
    candidates = set(Path(root).expanduser().glob('scan_*'))
    if extra_directory:
        candidates.add(Path(extra_directory).expanduser())
    dated = []
    for candidate in candidates:
        try:
            dated.append(((candidate/'manifest.json').stat().st_mtime_ns, candidate))
        except OSError:
            continue
    for _stamp, directory in sorted(dated, key=lambda item: (item[0], str(item[1])), reverse=True):
        if completed_mesh_scan(directory):
            return str(directory.resolve())
    return ''


def completed_surface_plan(path):
    try:
        path=Path(path).expanduser().resolve()
        manifest=json.loads((path.parent/'manifest.json').read_text())
        return path.is_file() and manifest.get('status')=='succeeded'
    except (OSError,ValueError,TypeError,AttributeError):
        return False


def latest_completed_plan(scan_directory, program=''):
    if not scan_directory:
        return ''
    candidates=[]
    for path in (Path(scan_directory)/'trajectories').glob('plan_*/trajectories.json'):
        try:
            manifest=json.loads((path.parent/'manifest.json').read_text())
            if (manifest.get('status')=='succeeded' and
                    (not program or manifest.get('config',{}).get('program')==program)):
                candidates.append((path.stat().st_mtime_ns,path))
        except (OSError,ValueError,TypeError,AttributeError):
            continue
    return str(max(candidates,key=lambda item:(item[0],str(item[1])))[1].resolve()) if candidates else ''

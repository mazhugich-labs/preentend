"""Offline planner and isolated action worker; geometry code has no ROS runtime dependency."""
import argparse
import json
import os
os.environ.setdefault('OMP_NUM_THREADS', '2')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
import sys
from .engine import atomic_json, new_directory, resolve_input, run_plan


def default_config():
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory('preentend_planner'))/'config/vehicle_programs.yaml')


def run_job(job):
    directory = Path(job['directory'])
    def progress(event):
        with (directory/'events.jsonl').open('a') as stream:
            stream.write(json.dumps(event)+'\n')
        print(event['stage']+': '+event['pattern']+' '+event['message'], flush=True)
    try:
        source = resolve_input(job.get('mesh_path', ''), job.get('scan_directory', ''), job.get('frame_id', ''))
        result = run_plan(source, job['config_file'], directory, progress, program=job.get('program', ''))
        print(json.dumps({key: result[key] for key in ('trajectories_path', 'segment_count', 'waypoint_count')}), flush=True)
        return 0
    except Exception as error:
        if not (directory/'manifest.json').exists():
            atomic_json(directory/'manifest.json', {'status': 'failed', 'message': str(error)})
        print('Surface planning failed: '+str(error), file=sys.stderr, flush=True)
        return 1


def main():
    parser = argparse.ArgumentParser(description='Project configurable box drawings onto a mesh as Cartesian poses.')
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument('--mesh')
    inputs.add_argument('--scan-directory')
    parser.add_argument('--frame', default='')
    parser.add_argument('--config', default=None)
    parser.add_argument('--program', default='', help='Named program in a path-family configuration')
    parser.add_argument('--output-directory')
    parser.add_argument('--job', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.job:
        return run_job(json.loads(Path(args.job).read_text()))
    if not args.mesh and not args.scan_directory:
        parser.error('specify --mesh or --scan-directory')
    try:
        source = resolve_input(args.mesh or '', args.scan_directory or '', args.frame)
        parent = Path(args.scan_directory).expanduser().resolve() if args.scan_directory else Path(source['mesh_path']).parent
        directory = new_directory(args.output_directory or str(parent/'trajectories'))
        job = {'directory': str(directory), 'mesh_path': source['mesh_path'], 'frame_id': source['frame_id'],
               'program': args.program,
               'config_file': str(Path(args.config or default_config()).expanduser().resolve())}
        atomic_json(directory/'request.json', job)
        print('Output: '+str(directory), flush=True)
        return run_job(job)
    except Exception as error:
        parser.exit(1, 'Surface planning failed: '+str(error)+'\n')


if __name__ == '__main__':
    sys.exit(main())

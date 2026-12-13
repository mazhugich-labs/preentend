"""Offline entry point and isolated worker for the processing action."""
import argparse
import json
import os
os.environ.setdefault('OMP_NUM_THREADS', '4')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
import sys

from .engine import atomic_json, input_descriptors, new_directory, run_pipeline


def default_config():
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory('preentend_perception'))/'config/processing.yaml')


def run_job(job):
    directory = Path(job['directory'])
    def progress(event):
        with (directory/'events.jsonl').open('a') as stream:
            stream.write(json.dumps(event)+'\n')
        print(f"[{event['stage_index']+1}/{event['total_stages']}] {event['stage']}: {event['event']}", flush=True)
    try:
        result = run_pipeline(job['config_file'], job['inputs'], directory, job.get('roi'), progress,
                              save_intermediate=job.get('save_intermediate'))
        print(json.dumps({key: result[key] for key in ('processing_id', 'cloud_path', 'mesh_path', 'output_points')}), flush=True)
        return 0
    except Exception as error:
        if not (directory/'manifest.json').exists():
            atomic_json(directory/'manifest.json', {'status': 'failed', 'message': str(error),
                                                     'processing_id': directory.name})
        print('Processing failed: '+str(error), file=sys.stderr, flush=True)
        return 1


def main():
    parser = argparse.ArgumentParser(description='Process recorded scan averages or fixed-frame PCD files.')
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument('--scan-directory')
    inputs.add_argument('--cloud', action='append', help='PCD file; repeat for several clouds in one frame')
    parser.add_argument('--frame', default='base_link', help='Fixed frame for --cloud inputs')
    parser.add_argument('--config', default=None)
    parser.add_argument('--output-directory', help='Parent directory for a new processing run')
    parser.add_argument('--job', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.job:
        return run_job(json.loads(Path(args.job).read_text()))
    if not args.scan_directory and not args.cloud:
        parser.error('specify --scan-directory or --cloud')
    try:
        inputs, roi = input_descriptors(args.scan_directory, args.cloud, args.frame)
        parent = args.output_directory or str(Path(args.scan_directory or args.cloud[0]).resolve().parent/'processing')
        if args.scan_directory and not args.output_directory:
            parent = str(Path(args.scan_directory).expanduser().resolve()/'processing')
        directory = new_directory(parent)
        job = {'directory': str(directory), 'config_file': str(Path(args.config or default_config()).expanduser().resolve()),
               'inputs': inputs, 'roi': roi}
        atomic_json(directory/'request.json', job)
        print('Output: '+str(directory), flush=True)
        return run_job(job)
    except Exception as error:
        parser.exit(1, 'Processing failed: '+str(error)+'\n')


if __name__ == '__main__':
    sys.exit(main())

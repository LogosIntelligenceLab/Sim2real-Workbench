#!/usr/bin/env python3
"""Convert a finished collection to a local LeRobot dataset."""
import argparse
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
for package in ('data/dataset_tools', 'data/recorder', 'core/common', 'core/description'):
    sys.path.insert(0, str(ROOT / 'src' / package / 'python'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    from scripts.collection.conversion_profiles import DEFAULT, catalog
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--raw-root', type=Path)
    source.add_argument('--recover', type=Path, metavar='RAW_ROOT',
                        help='Verify and close an interrupted collection without exporting')
    source.add_argument('--profiles', action='store_true')
    parser.add_argument('--profile', default=DEFAULT)
    parser.add_argument('--episode', action='append', dest='episode_names', help='Episode name, repeat to select several')
    parser.add_argument('--prompt', help='Override the prompt only for this dataset')
    parser.add_argument('--output-dir', type=Path, help='Parent directory for the converted dataset')
    parser.add_argument('--dataset-name',help='{task}_{YYYYMMDD}, e.g. fold_towel_20261020')
    parser.add_argument('--instruction',help='Task instruction written to every exported frame')
    parser.add_argument('--expected-job', type=Path)
    parser.add_argument('--workers',type=int,help='Override the profile worker count')
    parser.add_argument('--prepare', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    os.environ['HF_HUB_OFFLINE'] = '1'
    os.environ['HF_HUB_DISABLE_TELEMETRY'] = '1'
    from scripts.collection.export_workflow import run_workflow, prepare_job
    try:
        if args.recover is not None:
            from scripts.collection.export_support import recover_collection
            print(json.dumps(recover_collection(args.recover)))
            return
        if args.profiles:
            print(json.dumps(catalog(ROOT)))
            return
        options = dict(instruction=args.instruction, output_dir=args.output_dir, profile=args.profile,
                       episode_names=args.episode_names, prompt=args.prompt)
        if args.prepare:
            from scripts.collection.export_support import locked_source
            with locked_source(args.raw_root):
                print(json.dumps(prepare_job(ROOT, args.raw_root, args.dataset_name,
                    **options)), flush=True)
            return
        result = run_workflow(ROOT, args.raw_root, args.dataset_name, expected_job=args.expected_job,
            workers=args.workers, **options)
        print(result['dataset'])
    except KeyboardInterrupt:
        parser.exit(130, '[STOPPED] 任务已停止；重新运行可继续。原始采集数据保留。\n')
    except Exception as exc:
        parser.exit(1, f'[ERROR] {exc}\n')


if __name__ == '__main__':
    main()

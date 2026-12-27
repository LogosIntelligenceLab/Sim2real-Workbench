"""Exercise the local converter using isolated MCAP fixtures."""
import json
import os
from unittest.mock import patch
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


def main(root):
    root = Path(root).resolve()
    with tempfile.TemporaryDirectory(prefix='workbench-export-prepare-') as directory:
        workspace = Path(directory) / 'workspace'
        scripts = workspace / 'scripts/collection'
        scripts.mkdir(parents=True)
        for name in ('convert.py', 'export_support.py', 'export_workflow.py', 'conversion_profiles.py'):
            shutil.copy(root / 'scripts/collection' / name, scripts / name)
        (workspace / 'src').symlink_to(root / 'src', target_is_directory=True)
        shutil.copy(root / 'scripts/robot.py', workspace / 'scripts/robot.py')
        export = Path('configs/robots/g1/export.yaml')
        (workspace / export.parent).mkdir(parents=True)
        shutil.copy(root / export, workspace / export)
        shutil.copytree(root/'configs/conversion', workspace/'configs/conversion')
        source = Path(directory) / 'raw'
        bag = source / 'episodes/episode_000000/rosbag'
        bag.mkdir(parents=True)
        (bag / 'rosbag_0.mcap').write_bytes(b'fixture')
        (bag.parent / 'session.json').write_text(json.dumps({'bag_closed': True}))
        for phase in ('finished', 'done', 'stopped'):
            (source / 'collection.json').write_text(json.dumps({
                'format': 'raw_ros_episodes_v2', 'phase': phase,
                'episodes': ['episodes/episode_000000'],
                'profile': {'topics': {'/sim/robot/state': {'type': 'robot_interfaces/msg/RobotState'}}},
            }))
            result = subprocess.run([
                str(root / '.venv/bin/python'), str(scripts / 'convert.py'),
                '--prepare', '--raw-root', str(source), '--dataset-name', 'test_20261023',
                '--instruction', 'test instruction',
            ], cwd=root, capture_output=True, text=True, check=True)
            plan = json.loads(result.stdout)
            assert plan['mode'] == 'sim' and plan['source'] == str(source.resolve()), plan
            assert plan['name'] == 'test_20261023', plan
            assert Path(plan['dataset']) == workspace/'data/teleoperation_data/lerobot'/plan['name'], plan


        bound = Path(directory) / 'fold_towel_20261101'
        shutil.copytree(source, bound)
        manifest = bound / 'collection.json'
        record = json.loads(manifest.read_text())
        record['export_task'] = {'dataset_name': bound.name, 'instruction': 'Fold the {blue} towel.'}
        manifest.write_text(json.dumps(record))
        command = [str(root / '.venv/bin/python'), str(scripts / 'convert.py'),
                   '--prepare', '--raw-root', str(bound)]
        plan = json.loads(subprocess.check_output(command, text=True))
        assert (plan['name'], plan['instruction']) == (bound.name, record['export_task']['instruction'])
        target = Path(directory) / '自选目录 with spaces'
        target.mkdir()
        custom_plan = json.loads(subprocess.check_output(command + ['--output-dir', str(target)], text=True))
        assert Path(custom_plan['dataset']) == target/bound.name and custom_plan['job'] != plan['job']
        for invalid in (source, bound/'episodes', target/'missing'):
            refused = subprocess.run(command + ['--output-dir', str(invalid)], capture_output=True, text=True)
            assert refused.returncode and '目标目录' in refused.stderr, refused
        for override in (['--dataset-name','wrong_20261101'], ['--instruction','Wrong task']):
            refused = subprocess.run(command + override, capture_output=True, text=True)
            assert refused.returncode and '不一致' in refused.stderr, refused

        # Exercise the workflow's actual destinations and completed-job receipts.
        sys.path.insert(0, str(root))
        for package in ('data/recorder', 'data/dataset_tools', 'core/common', 'core/description'):
            sys.path.insert(0, str(root / 'src' / package / 'python'))
        from scripts.collection.export_workflow import prepare_job, run_workflow, validate_raw
        custom = workspace/'configs/robots/lab/export.yaml'
        custom.parent.mkdir(parents=True)
        archived = json.loads((source/'collection.json').read_text())
        archived['profile']['robot'] = 'lab'
        (source/'collection.json').write_text(json.dumps(archived))
        custom.write_text('sources: {body_state: {topics: {real: /sim/robot/state, sim: /lab/sim/state}}}')
        assert validate_raw(source, workspace)[1] == 'real'
        custom.write_text('sources: {body_state: {topics: {real: /sim/robot/state, sim: /sim/robot/state}}}')
        try:
            validate_raw(source, workspace)
        except ValueError as error:
            assert '唯一' in str(error)
        else:
            raise AssertionError('ambiguous state topics accepted')
        local = workspace/'configs/local/lab/export.yaml'
        local.parent.mkdir(parents=True)
        local.write_text('sources: {body_state: {topics: {real: /lab/state, sim: /sim/robot/state}}}')
        _, mode, _, selected = validate_raw(source, workspace)
        assert mode == 'sim' and selected == local
        custom.write_text('sources: {body_state: {topics: {real: /sim/robot/state, sim: /lab/sim/state}}}')
        local.write_text('sources: {body_state: {topics: {real: /unknown, sim: /unknown}}}')
        try:
            validate_raw(source, workspace)
        except ValueError as error:
            assert '唯一' in str(error)
        else:
            raise AssertionError('invalid local override silently fell back to shared config')
        sys.path.insert(0, str(root/'src/data/dataset_tools/test'))
        from lerobot_export_test import fixture
        from scripts.collection.export_support import source_snapshot
        raw = Path(directory)/'fixture'
        fixture(raw)
        config = workspace/'configs/robots/g1/export.yaml'
        config.write_text(config.read_text().replace('fps: 30', 'fps: 10').replace('image_size: null', 'image_size: [32, 48]'))
        before = source_snapshot(raw)
        options = dict(instruction='Fold the towel.')
        name = 'fixture_20261021'
        plan = prepare_job(workspace, raw, name, **options)
        try:
            run_workflow(workspace, raw, name, expected_job=workspace/'wrong', **options)
        except ValueError as exc:
            assert '已变化' in str(exc)
        else:
            raise AssertionError('Accepted stale conversion request')
        result = run_workflow(workspace, raw, name, expected_job=plan['job'], **options)
        assert result['phase'] == 'done' and result['validation']['frames'] > 0, result
        assert (Path(result['dataset'])/'meta/info.json').is_file()
        assert (Path(result['archive'])/'conversion_report.json').is_file()
        assert result == run_workflow(workspace, raw, name, **options)
        assert plan == prepare_job(workspace, raw, name, output_dir=Path(plan['dataset']).parent, **options)
        options['output_dir'] = target
        other = prepare_job(workspace, raw, name, **options)
        assert other['job'] != plan['job']
        custom_result = run_workflow(workspace, raw, name, expected_job=other['job'], **options)
        assert custom_result['phase'] == 'done' and Path(custom_result['dataset']) == target/name
        assert (target/name/'meta/info.json').is_file()
        assert (target/(name+'.archive')/'conversion_report.json').is_file()
        assert custom_result == run_workflow(workspace, raw, name, **options)
        try:
            run_workflow(workspace, raw, name, instruction='Different task.', output_dir=target)
        except FileExistsError:
            pass
        else:
            raise AssertionError('Accepted overwriting an existing conversion')
        assert source_snapshot(raw) == before
        # An abandoned session can be exported without editing the raw manifest.
        # Persisting recovery is a separate, explicitly locked operation.
        from scripts.collection.export_support import locked_source, recover_collection
        from robot_dataset_tools.lerobot_convert import bag_summary
        interrupted = Path(directory)/'interrupted_20261021'
        shutil.copytree(raw, interrupted)
        manifest = interrupted/'collection.json'
        document = json.loads(manifest.read_text())
        document.update(phase='collecting', saved_count=len(document['episodes']))
        for spec in document['profile']['topics'].values():
            spec['required'] = True
        manifest.write_text(json.dumps(document))
        for index, relative in enumerate(document['episodes']):
            episode = interrupted/relative
            (episode/'session.json').write_text(json.dumps(dict(phase='saved', start_unix_ns=index+1,
                bag_closed=True, episode_index=index)))
            counts = bag_summary(episode/'rosbag')['counts']
            metadata = dict(relative_file_paths=['rosbag_0.mcap'], message_count=sum(counts.values()),
                topics_with_message_count=[dict(topic_metadata=dict(name=t), message_count=n)
                                           for t, n in counts.items()])
            (episode/'rosbag/metadata.yaml').write_text(json.dumps(dict(rosbag2_bagfile_information=metadata)))
        snapshot = source_snapshot(interrupted)
        with locked_source(interrupted):
            for operation in (recover_collection, lambda p: run_workflow(workspace, p, p.name, **options)):
                try:
                    operation(interrupted)
                except ValueError as error:
                    assert '正在使用' in str(error)
                else:
                    raise AssertionError('active recorder lock ignored')
        result_interrupted = run_workflow(workspace, interrupted, interrupted.name, **options)
        assert result_interrupted['phase'] == 'done' and source_snapshot(interrupted) == snapshot
        assert recover_collection(interrupted)['phase'] == 'stopped'
        assert json.loads(manifest.read_text())['events'][-1]['kind'] == 'recovered'
        assert [row for row in source_snapshot(interrupted) if row[0] != 'collection.json'] == [
            row for row in snapshot if row[0] != 'collection.json']
        # A sparse selection uses capture IDs, not their row positions or output indices.
        subset = Path(directory)/'subset_20261021'
        shutil.copytree(raw, subset)
        manifest = subset/'collection.json'
        document = json.loads(manifest.read_text())
        document['export_task'] = dict(dataset_name=subset.name, instruction='Original instruction')
        manifest.write_text(json.dumps(document))
        snapshot = source_snapshot(subset)
        params = dict(episode_names=['episode_000001'], prompt='换个动作。', profile='lerobot_15hz')
        selection = prepare_job(workspace, subset, None, **params)
        assert selection['job'] != prepare_job(workspace, subset, None)['job']
        for key, value in [('episode_names', None), ('profile', 'lerobot_default'), ('prompt', None)]:
            other = prepare_job(workspace, subset, None, **{**params, key: value})
            assert other['job'] != selection['job']
        for invalid in ([], ['episode_000000'] * 2, ['episode_123456'], ['../episode_000000']):
            try:
                prepare_job(workspace, subset, None, episode_names=invalid)
            except ValueError:
                pass
            else:
                raise AssertionError(invalid)
        exported = run_workflow(workspace, subset, None, **params)
        assert exported['completed'] == exported['total'] == 1
        report = json.loads((Path(exported['archive'])/'conversion_report.json').read_text())
        assert report['source_episodes'] == params['episode_names'] and report['fps'] == 15
        assert report['instruction'] == params['prompt'] and report['validation']['instruction_verified']
        info = json.loads((Path(exported['dataset'])/'meta/info.json').read_text())
        assert info['fps'] == 15 and info['total_frames'] > 0
        settings = json.loads((Path(exported['archive'])/'conversion_config.json').read_text())
        assert settings['video'] == {'crf': 21, 'gop': 2}
        assert source_snapshot(subset) == snapshot
        assert prepare_job(workspace, subset, None)['instruction'] == 'Original instruction'
        platform = Path(directory)/'platform'
        fixture(platform, hardware=True, layout=dict(platform=True, robot='demo_bot',
            asset='demo_bot_two_axis', joint_names=['hip_joint', 'knee_joint'],
            hand_id='two_axis', hand_joints={'left': ['bend', 'spread']}))
        platform_name = 'two_axis_20261021'
        # A registered body may ship its own export mapping without a workspace entry.
        prefix = Path(directory) / 'overlay'
        marker = prefix / 'share/ament_index/resource_index/robot_bodies/demo_bot'
        marker.parent.mkdir(parents=True)
        marker.write_text('demo_description')
        shutil.copytree(root / 'src/hardware/examples/demo_bot/configs', prefix / 'share/demo_description/configs')
        with patch.dict(os.environ, AMENT_PREFIX_PATH=str(prefix)):
            assert prepare_job(workspace, platform, platform_name, **options)['mode'] == 'real'
            converted = run_workflow(workspace, platform, platform_name, **options)
        info = json.loads((Path(converted['dataset'])/'meta/info.json').read_text())
        assert info['robot_type'] == 'demo_bot'
        assert info['features']['action']['shape'] == [11]
        assert info['features']['observation.state']['shape'] == [14]
        print('Local conversion, validation, retry and raw preservation passed', result['validation'])


if __name__ == '__main__':
    main(sys.argv[1])

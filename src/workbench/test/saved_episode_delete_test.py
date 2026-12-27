"""Exercise deletion via an isolated Workbench and a real, simulator-only recorder."""
import fcntl
import json
import os
from pathlib import Path
import secrets
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from isolated_recorder import recorder_overlay


def main(binary, root):
    with tempfile.TemporaryDirectory(prefix='episode-delete-') as td:
        base = Path(td)
        env = recorder_overlay(base, root, os.environ.copy())
        env.update(ROS_DOMAIN_ID=str(100 + secrets.randbelow(100)), ROS_LOCALHOST_ONLY='1')
        # ROS_LOCALHOST_ONLY already selects loopback. Do not inherit a second
        # interface selection from the developer's sourced runtime environment.
        env.pop('CYCLONEDDS_URI', None)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            port = sock.getsockname()[1]
        raw = base/'raw'
        server = subprocess.Popen([binary, '--host', '127.0.0.1', '--port', str(port),
            '--state-dir', str(base/'state'), '--collections-dir', str(raw)], env=env)

        def call(path='/api/status', body=None):
            req = Request(f'http://127.0.0.1:{port}{path}', data=None if body is None else json.dumps(body).encode(),
                          headers={'Content-Type': 'application/json'})
            with urlopen(req, timeout=35) as response:
                return json.load(response)

        def wait(predicate):
            deadline = time.monotonic()+15
            while time.monotonic()<deadline:
                try:
                    state = call()
                    if predicate(state):
                        return state
                except OSError:
                    pass
                time.sleep(.1)
            raise AssertionError('Workbench status timeout')

        def refuse(payload):
            try:
                result = call('/api/episodes/delete-saved',payload)
            except HTTPError as exc:
                assert exc.code == 409
            else:
                assert result['ok'] is False, result

        instance = None
        try:
            wait(lambda s: True)
            call('/api/target',{'target':'simulator','assembly':'g1'})
            settings = dict(session='test_20261101',instruction='Test capture.',num_episodes=4)
            def launch(**kwargs):
                result = call('/api/tasks/collection/start',dict(settings,request_id=secrets.token_hex(6),**kwargs))
                return result['instance_id']
            instance = launch()
            wait(lambda s:s['collection'].get('controllable'))
            def control(action, **kwargs):
                result = call('/api/episodes/'+action,dict(instance_id=instance,request_id=secrets.token_hex(6),**kwargs))
                assert result['ok'],result
                return result['status']
            for i in range(2):
                attempt = control('start',episode_index=i)['attempt_id']
                control('save',episode_index=i,attempt_id=attempt)
            capture=wait(lambda s:len(s['collection']['episodes'])==2)['collection']
            output = Path(capture['output'])
            def payload(index):
                row=capture['episodes'][index]
                return dict(name=row['name'],start_id=row['start_id'],output=str(output),
                            instance_id=instance,request_id=secrets.token_hex(6))
            first, second = payload(0), payload(1)
            # Another task can have the very same folder and episode names.
            old=base/'another-parent'/output.name
            shutil.copytree(output,old)
            manifest=old/'collection.json'
            old_summary=json.loads(manifest.read_text())
            old_summary.update(created_unix_ns=1790000000000000001,phase='finished')
            manifest.write_text(json.dumps(old_summary))
            def history(path):
                return call('/api/collection/history?path='+str(path))
            assert history(base/'future-task')['episodes']==[]
            assert not history(output)['interrupted']
            manifest.write_text(json.dumps(dict(old_summary,phase='collecting')))
            assert history(old)['interrupted']
            attempt = old/'episodes/.episode_000002.aBc123'
            attempt.mkdir()
            assert not history(old)['interrupted']
            attempt.rmdir()
            manifest.write_text(json.dumps(old_summary))
            old_view=history(old)
            assert old_view['collection_id']==str(old_summary['created_unix_ns'])
            historical=dict(first,output=str(old),collection_id=old_view['collection_id'])
            historical.pop('instance_id')
            refuse(dict(historical,collection_id='1'))
            refuse(dict(historical,start_id='1'))
            alias=base/'alias'
            alias.symlink_to(old)
            refuse(dict(historical,output=str(alias)))
            with_lock=os.open(old,os.O_RDONLY|os.O_DIRECTORY)
            try:
                fcntl.flock(with_lock,fcntl.LOCK_EX)
                refuse(historical)
            finally:
                os.close(with_lock)
            assert call('/api/episodes/delete-saved',historical)['ok']
            assert call('/api/episodes/delete-saved',historical)['ok']
            assert [row['name'] for row in history(old)['episodes']]==[second['name']]
            assert (old.parent/'.deleted-episodes'/old.name/(first['name']+'.'+first['start_id'])/'session.json').is_file()
            assert len(call()['collection']['episodes'])==2 and (output/'episodes'/first['name']).is_dir()
            refuse(dict(first,instance_id='stale'))
            refuse(dict(first,name='../outside'))
            refuse(dict(first,start_id='1'))
            attempt = control('start',episode_index=2)['attempt_id']
            refuse(first)
            control('discard',episode_index=2,attempt_id=attempt)
            assert call('/api/episodes/delete-saved',first)['ok']
            assert call('/api/episodes/delete-saved',first)['ok']
            capture_now=call()['collection']
            assert capture_now['saved_count']==1 and capture_now['episodes'][0]['name']==second['name'], capture_now
            def intact_in_trash(item):
                recovered=raw/'.deleted-episodes'/settings['session']/(item['name']+'.'+item['start_id'])
                assert (recovered/'rosbag/metadata.yaml').is_file()
                assert not (output/'episodes'/item['name']).exists()
            intact_in_trash(first)
            control('stop')
            wait(lambda s:not s['modules']['collection']['active'])
            instance=None
            fd=os.open(output,os.O_RDONLY|os.O_DIRECTORY)
            try:
                fcntl.flock(fd,fcntl.LOCK_EX)
                refuse(second)
            finally:
                os.close(fd)
            assert call('/api/episodes/delete-saved',second)['ok']
            assert call('/api/episodes/delete-saved',second)['ok']
            intact_in_trash(second)
            summary=json.loads((output/'collection.json').read_text())
            assert summary['episodes']==[] and summary['saved_count']==0 and summary['phase']=='finished'
            assert sum(ev['kind']=='deleted' for ev in summary['events'])==2
            # The overlay profile uses a private ROS domain. Resume with that exact
            # profile, not the live Workbench's (deliberately different) ROS domain.
            resumed_process=subprocess.run([str(Path(root)/'install/robot_recorder/lib/robot_recorder/episode_recorder'),
                '--config',str(base/'recording.yaml'),'--output',str(output),'--body-only',
                '--num-episodes','4','--resume'],input='stop\n',text=True,capture_output=True,
                timeout=15,check=True,env=env)
            resumed=next(json.loads(line) for line in resumed_process.stdout.splitlines() if line.startswith('{'))
            assert resumed['episode_index']==2 and resumed['saved_count']==0, resumed
            print('PASS: idle, recording guard, offline/export lock, retry, trash and resume')
        finally:
            if instance:
                try:
                    call('/api/tasks/collection/stop',dict(instance_id=instance,request_id=secrets.token_hex(6)))
                    wait(lambda s:not s['modules']['collection']['active'])
                except Exception:
                    pass
            server.terminate()
            server.wait(timeout=5)


if __name__=='__main__':
    main(*sys.argv[1:])

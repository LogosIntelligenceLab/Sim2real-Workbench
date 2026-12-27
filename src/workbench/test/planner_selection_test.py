"""Real Planner process ownership and selection; isolated domain, no RobotIO."""
import json,os,socket,subprocess,sys,tempfile,time
from pathlib import Path
from isolated_configs import config_workspace, enable_body_input
from urllib.request import Request,urlopen
from urllib.error import HTTPError

def main(binary,root):
    root = Path(root).resolve()
    with tempfile.TemporaryDirectory(prefix='planner-selection-') as directory, \
            socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as voice:
        base=Path(directory)
        root = config_workspace(root, base)
        enable_body_input(root)
        # Exercise actual Planner publication without proprietary model weights.
        import yaml
        cfg=json.loads((Path(root)/'configs/robots/g1/retarget/gmr.json').read_text())
        replay=base/'standing.motion'
        row=' '.join(map(str,cfg['default_joint_pos']+[0.,0.,.79,1.,0.,0.,0.]))
        replay.write_text('g1_reference_replay_v1 50 3000\n'+' '.join(cfg['reference_joint_names'])+'\n'+(row+'\n')*3000)
        planner=Path(root)/'configs/robots/g1/planner'/f'{base.name}.yaml'
        profile=yaml.safe_load((root/'src/motion/planner/examples/g1/replay.yaml').read_text())
        with socket.socket() as sock:sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
        with socket.socket() as sock:sock.bind(('127.0.0.1',0));viewer_port=sock.getsockname()[1]
        env={**os.environ,'ROS_DOMAIN_ID':'210','ROS_LOCALHOST_ONLY':'0',
             'XDG_STATE_HOME':str(base/'xdg-state'),
             'CYCLONEDDS_URI':'<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'}
        recording = root / 'configs/robots/g1/recorder.yaml'
        settings = yaml.safe_load(recording.read_text())
        settings['ros_domain_id'] = int(env['ROS_DOMAIN_ID'])
        recording.write_text(yaml.safe_dump(settings))
        env['SIM2REAL_WORKSPACE'] = str(root)
        # A simulated flow can use a private provider without reaching the robot.
        voice.bind(str(base / 'simulation.sock'))
        voice.settimeout(2)
        env.update(SIM2REAL_SIM_PRESET='0', SIM2REAL_SIM_VOICE_SOCKET=str(base / 'simulation.sock'),
                   SIM2REAL_VOICE_SOCKET=str(base / 'unused.sock'))
        env['SIM2REAL_RETARGET_CONFIG']='gmr.json'
        # A failed rejection must never reach the real robot launcher.
        live_block=base/'xdg-state/sim2real/wbc-live-disabled'
        live_block.parent.mkdir(parents=True)
        live_block.write_text('Planner selection test: no real RobotIO')
        cmd=[binary,'--host','127.0.0.1','--port',str(port),'--reference-viewer-port',str(viewer_port),'--state-dir',str(base/'state'),'--collections-dir',str(base/'collections')]
        server=None;instance=None;collector_instance=None;controller_node=None
        def request(path='/api/status',body=None):
            try:
                with urlopen(Request(f'http://127.0.0.1:{port}'+path,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'}),timeout=15) as r:return json.load(r)
            except HTTPError as error:
                error.msg = error.read().decode()
                raise
        def reject(path,body):
            try:request(path,body)
            except HTTPError as e:assert e.code==409;return
            raise AssertionError('Invalid request accepted: '+path)
        def start():
            nonlocal server
            server=subprocess.Popen(cmd,env=env,cwd=root,stdout=subprocess.DEVNULL)
            for _ in range(100):
                try:return request()
                except OSError:time.sleep(.05)
            raise AssertionError('No workbench')
        endpoint = '/api/reference/config'
        robot = dict(target='robot', assembly='g1_revo2')
        simulator = dict(target='simulator', assembly='g1')
        selection = dict(simulator, source='planner', config=planner.name)
        try:
            initial = start()
            assert initial['reference_source'] == 'retarget'
            joint = 'motionplanner.yaml'
            backend = yaml.safe_load((planner.parent / joint).read_text())['backend']
            installed = backend in initial['reference_backends']['planner']
            assert initial['planner_configs'] == ([joint] if installed else [])
            if installed:
                assert initial['planner_config'] == joint
                if 'ik' in initial['reference_backends']['hybrid_retarget']:
                    assert initial['input_source'] == 'vr'
                    assert initial['retarget_config'] == 'gmr.json'
                    assert initial['hybrid_planner_configs'] == [joint]
                    request(endpoint, dict(robot, source='retarget+planner'))
                    current = request()
                    assert current['reference_mode'] == 'retarget+planner'
                    assert current['retarget_config'] == 'gmr.json'
                    assert current['retarget_configs'] == initial['hybrid_retarget_configs']
                    assert 'gmr.json' in current['retarget_configs']
                    assert set(current['retarget_configs']) == set(initial['retarget_configs'])
                    args = current['modules']['retarget']['command']
                    assert args[args.index('--retarget-config') + 1].endswith('/gmr.json')
                request(endpoint, dict(robot, source='retarget'))
                assert request()['retarget_config'] == 'gmr.json'
            for name in ('replay.yaml', 'unknown.yaml', '../wbc/mimiclite_v1_1.yaml'):
                reject(endpoint, dict(robot, config=name, source='planner'))
            if initial['capabilities']['vla']:
                request(endpoint, dict(robot, source='vla'))
                assert ('--planner-config' in request()['modules']['retarget']['command']) == installed
            else:
                reject(endpoint, dict(robot, source='vla'))
                assert '--vla-host' not in initial['modules']['retarget']['command']
            request(endpoint, dict(robot, source='retarget'))
            request('/api/target', simulator)
            current = request()
            assert 'replay.yaml' not in current['planner_configs']
            assert '--voice-prompts' in current['modules']['wbc']['command']
            assert '--no-voice-prompts' not in current['modules']['retarget']['command']
            assert '--voice-prompts' in current['modules']['collection']['command']
            backends = current['reference_backends']
            expected = ([joint] if installed else [])
            assert current['planner_configs'] == expected
            assert current['hybrid_planner_configs'] == (
                [joint] if installed and 'ik' in backends['hybrid_retarget'] else [])
            reject(endpoint, dict(simulator, source='planner', config='unknown.yaml'))
            profile.update(planner_only=False, artifact=str(replay), allow_hybrid=False)
            planner.write_text(yaml.safe_dump(profile))
            reject(endpoint, dict(simulator, source='retarget+planner', config=planner.name))
            reject(endpoint, dict(simulator, source='planner', config='replay.yaml'))
            # A Planner extension must opt in to Hybrid with G1 joint references.
            profile.update(planner_only=False, artifact=str(replay), allow_hybrid=True)
            planner.write_text(yaml.safe_dump(profile))
            hybrid = dict(selection, source='retarget+planner')
            if 'ik' in backends['hybrid_retarget']:
                request(endpoint, hybrid)
                assert sorted(request()['hybrid_planner_configs']) == sorted(([joint] if installed else []) + [planner.name])
                assert request()['reference_mode'] == 'retarget+planner'
                assert request()['retarget_config'] == 'gmr.json'
            else:
                assert not request()['hybrid_planner_configs']
                reject(endpoint, hybrid)
            request(endpoint, dict(selection, source='retarget'))
            assert request()['retarget_config'] == 'gmr.json'
            for name, source in [('anchor_1.yaml', 'body'),
                                 ('scalebfm.yaml', 'vr')]:
                request('/api/input-source', dict(simulator, source=source))
                if name not in current['wbc_configs']:
                    reject('/api/wbc/config', dict(simulator, config=name))
                    continue
                request('/api/wbc/config', dict(simulator, config=name))
                args = request()['modules']['wbc']['command']
                assert args[args.index('--config') + 1] == str(Path(root) / 'configs/robots/g1/wbc' / name)
            request('/api/wbc/config', dict(simulator, config='mimiclite_v1_1.yaml'))
            request(endpoint, selection)
            # Publication, recorder and process ownership use a long simulator-only fixture.
            request('/api/tasks/planner/start',dict(request_id='start-planner'))
            for _ in range(100):
                module=request()['modules']['planner']
                if module.get('active') and module['status']=='running':break
                time.sleep(.05)
            assert module['active'] and module['status']=='running',module
            instance=module['instance_id']
            due=time.monotonic()+60
            while time.monotonic()<due:
                preview=request()['modules']['planner']
                if preview.get('viewer_proxy_url'):break
                time.sleep(.1)
            assert preview.get('viewer_proxy_url')=='/viewers/reference/',preview
            with urlopen(f'http://127.0.0.1:{port}/viewers/reference/',timeout=10) as response:
                assert response.status==200 and b'<html' in response.read().lower()
            for _ in range(200):
                if request().get('reference_status',{}).get('mode')=='planner':break
                time.sleep(.1)
            assert request().get('reference_status',{}).get('mode')=='planner',request('/api/logs/planner')
            # A running supervisor may still be loading the robot and model.
            # Count publishers after the Reference node reports its ready mode.
            probe=subprocess.check_output([sys.executable,str(Path(root)/'src/workbench/scripts/check_topics.py'),'/robot/reference'],env=env,text=True)
            assert json.loads(probe)['/robot/reference']==1,(probe,request()['modules']['planner'],request('/api/logs/planner'))
            # A live mode request keeps the same producer; no body input means it waits in Planner.
            request('/api/reference/config',{**selection,'source':'retarget'})
            assert request()['modules']['retarget']['instance_id']==instance
            request('/api/reference/config',selection)
            reject('/api/tasks/retarget/start',dict(request_id='duplicate-source'))
            # Real recorder startup and episode save with Planner references and
            # controllers only; no human body, WBC or camera publishers exist.
            os.environ.update({key:env[key] for key in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','CYCLONEDDS_URI')})
            import rclpy
            import uuid
            from robot_interfaces.msg import VrInput
            from mcap.reader import make_reader
            rclpy.init()
            controller_node=rclpy.create_node('planner_recording_test')
            controllers=controller_node.create_publisher(VrInput,'/pico/controllers',8)
            controller_stream=str(uuid.uuid4());controller_sequence=0
            def pump(seconds):
                nonlocal controller_sequence
                due=time.monotonic()+seconds
                while time.monotonic()<due:
                    message=VrInput();message.stream_id=controller_stream
                    message.sequence=controller_sequence;controller_sequence+=1
                    message.left_valid=message.right_valid=True
                    message.sample_timestamp_ns=message.read_timestamp_ns=time.monotonic_ns()
                    controllers.publish(message)
                    rclpy.spin_once(controller_node,timeout_sec=.01)
                    time.sleep(.01)
            launched=request('/api/tasks/collection/start',dict(request_id='planner-recording',session='planner_20261101',instruction='Walk forward.',num_episodes=2))
            collector_instance=launched['instance_id']
            for _ in range(100):
                pump(.1)
                capture=request()['collection']
                if capture.get('controllable') and capture.get('status',{}).get('state')=='idle':break
            assert capture.get('controllable'),(capture,request('/api/logs/collection'))
            request('/api/episodes/start',dict(request_id='record',instance_id=collector_instance,episode_index=0,attempt_id=None))
            pump(1)
            recording=request()['collection']['status'];assert recording['state']=='record',recording
            request('/api/episodes/save',dict(request_id='save',instance_id=collector_instance,episode_index=0,attempt_id=recording['attempt_id']))
            for _ in range(100):
                pump(.1)
                capture=request()['collection']
                if capture.get('status',{}).get('saved_count')==1:break
            assert capture['status']['saved_count']==1,(capture,request('/api/logs/collection'))
            events=[]
            while 'record.saved' not in events:
                event = json.loads(voice.recv(2048))
                assert event['robot']=='g1'
                if event['event'].startswith('record.'):
                    events.append(event['event'])
            assert events == ['record.ready', 'record.start', 'record.saved'], events
            bag=next((Path(capture['output'])/'episodes').glob('episode_*/rosbag/*.mcap'))
            with bag.open('rb') as stream:
                topics={channel.topic for _,channel,_ in make_reader(stream).iter_messages()}
            assert '/robot/reference' in topics and '/pico/controllers' in topics and '/sim/reference/status' in topics,topics
            assert '/robot/body' not in topics and '/pico/body_raw' not in topics,topics
            request('/api/tasks/collection/stop',dict(request_id='stop-recording',instance_id=collector_instance))
            for _ in range(100):
                if not request()['modules']['collection']['active']:break
                time.sleep(.05)
            assert not request()['modules']['collection']['active'];collector_instance=None
            server.terminate();server.wait(timeout=5)
            after=start();assert after['reference_source']=='planner' and after['modules']['planner']['instance_id']==instance
            request('/api/tasks/planner/stop',dict(request_id='stop',instance_id=instance))
            for _ in range(100):
                if not request()['modules']['planner']['active']:break
                time.sleep(.05)
            assert not request()['modules']['planner']['active'];instance=None
            request('/api/reference/config',{**selection,'source':'retarget'})
            assert request()['reference_source']=='retarget'
            print('Planner selection, launch, mutual exclusion, ownership across restart and stop passed')
        finally:
            if collector_instance:
                try:request('/api/tasks/collection/stop',dict(request_id='cleanup-recorder',instance_id=collector_instance))
                except Exception:pass
            if controller_node:
                controller_node.destroy_node();rclpy.shutdown()
            if instance:
                try:request('/api/tasks/planner/stop',dict(request_id='cleanup',instance_id=instance))
                except Exception:pass
            if server and server.poll() is None:server.terminate();server.wait(timeout=5)
            planner.unlink(missing_ok=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2])

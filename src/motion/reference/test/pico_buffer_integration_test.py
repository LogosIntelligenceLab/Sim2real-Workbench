"""Real Reference/IK/hand path on an isolated ROS domain; no RobotIO/WBC."""
import os
os.environ.update(ROS_DOMAIN_ID='229', ROS_LOCALHOST_ONLY='0',
    CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "scripts/test"))
from voice_fixture import voice_fixture
import numpy as np
import yaml
import rclpy
from robot_interfaces.msg import PicoBody, VrInput, RobotReference, HumanBodyReference
from std_msgs.msg import String
from pico_fixture import standing_fixture


def main(binary, root, retarget_config='gmr.json', voice='enabled', auto_resume='disabled'):
    root=Path(root).resolve()
    seed=[0,0,.8,1,0,0,0]+[-.2,0,0,.4,-.2,0,-.2,0,0,.4,-.2,0,0,0,0,.4,0,1.2,0,0,0,0,-.4,0,1.2,0,0,0,0]
    names,poses=standing_fixture(seed)
    rclpy.init();node=rclpy.create_node('pico_buffer_integration')
    body_pub=node.create_publisher(PicoBody,'/pico/body_raw',128)
    vr_pub=node.create_publisher(VrInput,'/pico/controllers',128)
    commands=node.create_publisher(String,'/sim/reference/command',8)
    refs=[];states=[];humans=[]
    node.create_subscription(RobotReference,'/robot/reference',refs.append,256)
    node.create_subscription(HumanBodyReference,'/robot/body',humans.append,256)
    node.create_subscription(String,'/sim/reference/status',lambda m:states.append(json.loads(m.data)),64)
    stream=str(uuid.uuid4());seq=0;shift=0.;heading=0.;trigger=.7;send_body=True;right_click=False;arm_raise=0.
    sdk_offset=10**12
    with tempfile.TemporaryDirectory(prefix='pico-buffer-') as directory, voice_fixture(directory) as (env, spoken):
        log_path=Path(directory)/'reference.log'
        expected=[]
        auto_max_step=None
        def expect_prompt(text):
            if voice=='enabled':expected.append(text)
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                actual=spoken.read_text().splitlines() if spoken.exists() else []
                if actual==expected:return
                time.sleep(.01)
            assert actual==expected,(actual,expected)
        def expect_unchanged():
            assert (spoken.read_text().splitlines() if spoken.exists() else [])==expected
        config=yaml.safe_load((root/'configs/robots/g1/reference.yaml').read_text())
        config['retarget_config']=str(root/'configs/robots/g1/retarget'/retarget_config)
        config['planner_config']=str(root/'src/motion/planner/examples/g1/replay.yaml')
        config['pico_buffer']['auto_resume_after_outage']=auto_resume=='enabled'
        if voice=='disabled' and auto_resume!='enabled':
            config['pico_buffer']['latest_frame']=False
        config_path=Path(directory)/'reference.yaml';config_path.write_text(yaml.safe_dump(config))
        with log_path.open('w') as log:
            command=[binary,'--config',str(config_path),'--target','simulator',
                '--no-viewer','--actual-human-height','1.7',
                '--min-link-height-align-strategy','none']
            if voice!='enabled':command.append('--no-voice-prompts')
            child=subprocess.Popen(command,env=env,stdout=log,stderr=log)
            def pump(seconds):
                nonlocal seq
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    start=time.monotonic();mono=time.monotonic_ns();wall=time.time_ns();seq+=1
                    m=PicoBody();m.header.frame_id='pico_sdk_unity';m.header.stamp.sec,m.header.stamp.nanosec=divmod(wall,10**9)
                    m.stream_id=stream;m.sequence=seq;m.sample_timestamp_ns=mono;m.sdk_timestamp_ns=mono+sdk_offset
                    m.joint_names=names;p=poses.copy()
                    c,s=np.cos(heading),np.sin(heading)
                    p[:,:3]=p[:,:3]@np.array([[c,0,-s],[0,1,0],[s,0,c]])
                    qv=p[:,3:6].copy();qw=p[:,6].copy();yv=np.array([0,np.sin(heading/2),0]);c=np.cos(heading/2)
                    p[:,3:6]=c*qv+qw[:,None]*yv+np.cross(yv,qv);p[:,6]=c*qw-qv@yv
                    p[:,0]+=shift
                    for i,scale in [(16,1/3),(18,2/3),(20,1),(22,1)]:p[i,1]+=arm_raise*scale
                    m.joint_poses=p.flatten().tolist()
                    if send_body:body_pub.publish(m)
                    v=VrInput();v.header.stamp=m.header.stamp;v.stream_id=stream;v.sequence=seq
                    v.sample_timestamp_ns=m.sdk_timestamp_ns;v.read_timestamp_ns=mono
                    v.left_valid=v.right_valid=True;v.left_trigger=v.right_trigger=trigger
                    v.right_axis_click=right_click;vr_pub.publish(v)
                    while time.monotonic()-start<.01:rclpy.spin_once(node,timeout_sec=.001)
                    assert child.poll() is None,log_path.read_text()[-5000:]
            def wait_phase(phase,timeout=5):
                end=time.monotonic()+timeout
                while time.monotonic()<end:
                    pump(.1)
                    if states and states[-1].get('pico_buffer',{}).get('phase')==phase:return
                raise AssertionError(states[-2:])
            def resume_button():
                nonlocal right_click
                right_click=True;pump(.12);right_click=False;pump(.04)
            def resume_events(start, after_ns):
                # Reference publishes the latest solve. A given event may first
                # reach us on a later frame, but must belong to this exact gap.
                for h in humans[start:]:
                    metadata = json.loads(h.configuration_json)
                    event = metadata.get('pico_last_resume', {})
                    if (event.get('source_stream_id') == stream and event['solve_tick_ns'] >= after_ns
                            and metadata['pico_buffer']['phase'] == 'playing'):
                        yield event

            def vector(m):return np.array([*m.root_pos_w,*m.root_quat_wxyz,*m.joint_pos,*[x for h in m.hands for x in h.joint_pos]])
            def constant_tail():
                assert len(refs)>=10
                values=np.array([vector(m) for m in refs[-10:]])
                assert np.max(np.abs(values-values[0]))<1e-7, 'Body or grasp changed while holding'
                return values[-1]
            try:
                wait_phase('playing',12);pump(1)
                status=states[-1]['pico_buffer']
                if config['pico_buffer'].get('latest_frame',False):
                    assert status['latest_frame'] and status['delay_ms']==0 and status['queued_frames']==1
                    for h in humans[-10:]:
                        p=json.loads(h.configuration_json)['pico_interpolation']
                        assert p['latest_frame'] and p['alpha']==0
                        assert p['lower_sequence']==p['upper_sequence']==h.source_sequence
                else:
                    assert abs(status['sample_input_age_ms']-config['pico_buffer']['delay_ms'])<1
                expect_unchanged()  # Initial buffer filling is silent.
                assert len(refs[-1].hands)==2 and all(h.valid for h in refs[-1].hands)
                # A short input gap must resume on the delayed timeline without
                # a recovery ramp. Inspect per-frame data, not the slower status topic.
                send_body=False;pump(.08);human_start=len(humans)
                resume_ns=time.monotonic_ns()
                send_body=True;pump(.5)
                assert any(p.get('body_recovery') == 'direct' and 'recovery_alpha' not in p
                           for p in resume_events(human_start, resume_ns)), 'Missing direct resume'
                # Controllers keep changing during body outage; both outputs must freeze.
                send_body=False;trigger=.05;pump(.8);held=constant_tail()
                assert states[-1]['holding']
                expect_unchanged()  # Buffer exhaustion alone stays silent.
                pump(.5);expect_unchanged()
                start=len(refs);human_start=len(humans);resume_ns=time.monotonic_ns()
                send_body=True;shift=.06;heading=.1
                wait_phase('playing')
                # XY and yaw alone must reconnect without a fixed pose blend.
                reconnects = resume_events(human_start, resume_ns)
                assert any(p.get('body_recovery')=='reconnect' and p.get('alignment_blend') is False
                           for p in reconnects), 'Expected direct XY/yaw reattachment'
                # Repeated gaps and automatic recovery must also stay silent.
                send_body=False;pump(.4);expect_unchanged()
                send_body=True;wait_phase('playing');pump(.7)
                assert np.max(np.abs(vector(refs[-1])-held))>.001
                recovered=np.array([vector(m) for m in refs[start:]])
                outage_drift=float(np.max(np.linalg.norm(recovered[:,:2]-held[:2],axis=1)))
                assert outage_drift<.005, f'Outage translation replayed on recovery: {outage_drift:.6f} m'
                outage_turn=float(np.max(2*np.arccos(np.clip(np.abs(recovered[:,3:7]@held[3:7]),0,1))))
                assert outage_turn<.02, f'Outage turn replayed on recovery: {outage_turn:.6f} rad'
                assert states[-1]['pico_buffer']['outage_refills']>=1
                expect_unchanged()
                # Large movement either reanchors automatically or retains the
                # opt-out's manual gate. Both paths discard outage travel.
                send_body=False;pump(.7);held=constant_tail()
                expect_unchanged()
                start=len(refs);human_start=len(humans);state_start=len(states)
                send_body=True;shift=.9
                if auto_resume=='enabled':heading+=.9;arm_raise=.3
                else:
                    wait_phase('manual_resume_required');pump(.5);expect_prompt('已中断。')
                    pump(.5);expect_unchanged()
                    assert np.max(np.abs(constant_tail()-held))<1e-7
                    start=len(refs);resume_button();expect_prompt('已恢复。')
                if auto_resume!='enabled':wait_phase('recovering')
                wait_phase('playing',6);pump(.7)
                large_outage_drift=float(np.max(np.linalg.norm(np.array([vector(m)[:2] for m in refs[start:]])-held[:2],axis=1)))
                assert large_outage_drift<.005, f'Confirmed outage replayed translation: {large_outage_drift:.6f} m'
                if auto_resume=='enabled':
                    expect_unchanged()
                    assert not any(s['pico_buffer']['manual_resume_required'] for s in states[state_start:])
                    turn_error=float(np.max(2*np.arccos(np.clip(np.abs(np.array([vector(m)[3:7] for m in refs[start:]])@held[3:7]),0,1))))
                    assert turn_error<.02, f'Automatic recovery replayed outage yaw: {turn_error:.6f} rad'
                    # A changed arm pose must move through intermediate aligned
                    # targets over the existing 500 ms blend, not jump at refill.
                    frames=humans[max(0,human_start-1):]
                    positions=np.array([np.array(h.joint_poses).reshape(24,7)[:,:3] for h in frames])
                    assert np.linalg.norm(positions[-1,22]-positions[0,22])>.2
                    auto_max_step=float(np.max(np.linalg.norm(np.diff(positions,axis=0),axis=2)))
                    assert auto_max_step<.06, f'Automatic recovery target jumped: {auto_max_step:.6f} m'
                resume_button();expect_unchanged()  # Repeated resume stays silent.
                # Pause is immediate and does not force a standing/default pose.
                commands.publish(String(data=json.dumps({'paused':True})));pump(.5);held=constant_tail()
                expect_prompt('已暂停。')
                if auto_resume=='enabled':stream=str(uuid.uuid4());seq=0
                shift=1.0;trigger=.9;pump(.4);assert np.max(np.abs(constant_tail()-held))<1e-7
                commands.publish(String(data=json.dumps({'paused':False})));wait_phase('playing',6)
                pump(.7)
                expect_prompt('已恢复。')
                resume_drift=np.linalg.norm(vector(refs[-1])[:2]-held[:2])
                assert resume_drift<.005, f'Paused human translation replayed on resume: {resume_drift:.6f} m'
                # Translation and yaw during a second pause must be discarded,
                # including transient motion during the recovery blend.
                commands.publish(String(data=json.dumps({'paused':True})));pump(.4);held=constant_tail()
                expect_prompt('已暂停。')
                shift+=.3;heading=.6;pump(.4);constant_tail();start=len(refs)
                commands.publish(String(data=json.dumps({'paused':False})));wait_phase('playing',6);pump(.7)
                expect_prompt('已恢复。')
                resumed=np.array([vector(m) for m in refs[start:]])
                turn_drift=float(np.max(np.linalg.norm(resumed[:,:2]-held[:2],axis=1)))
                turn_error=float(np.max(2*np.arccos(np.clip(np.abs(resumed[:,3:7]@held[3:7]),0,1))))
                assert turn_drift<.005, f'Paused turn/translation moved root: {turn_drift:.6f} m'
                assert turn_error<.02, f'Paused turn rotated root: {turn_error:.6f} rad'
                # Reanchoring must still follow new motion after resume.
                before=vector(refs[-1]);shift+=.06;pump(.8)
                assert np.linalg.norm(vector(refs[-1])[:2]-before[:2])>.02
                if auto_resume=='enabled':
                    for reset in ('stream','forward','backward'):
                        held=vector(refs[-1]);human_start=len(humans);start=len(refs);state_start=len(states)
                        count=states[-1]['pico_buffer']['clock_resets']
                        if reset=='stream':stream=str(uuid.uuid4());seq=0
                        elif reset=='forward':sdk_offset+=440_440_940_000
                        else:sdk_offset=10**12
                        shift+=1.;heading+=.8
                        if reset=='forward':arm_raise=0.
                        resume_ns=time.monotonic_ns();pump(.9)
                        status=states[-1]['pico_buffer']
                        assert status['clock_resets']==count+1 and status['phase']=='playing',status
                        assert status['delay_ms']==0 and status['queued_frames']==1
                        assert not any(s['pico_buffer']['manual_resume_required'] for s in states[state_start:])
                        expect_unchanged()
                        assert any(p.get('body_recovery')=='reconnect' and p['alignment_blend']==(reset=='forward')
                                   and p['lower_sequence']==p['upper_sequence'] and p['latest_frame']
                                   for p in resume_events(human_start,resume_ns)),reset
                        recovered=np.array([vector(m) for m in refs[start:]])
                        assert np.max(np.linalg.norm(recovered[:,:2]-held[:2],axis=1))<.005
                        assert np.max(2*np.arccos(np.clip(np.abs(recovered[:,3:7]@held[3:7]),0,1)))<.02
                        if reset=='forward':
                            wrist=np.array([np.array(h.joint_poses).reshape(24,7)[22,:3] for h in humans[human_start-1:]])
                            assert np.linalg.norm(wrist[-1]-wrist[0])>.2
                            assert np.max(np.linalg.norm(np.diff(wrist,axis=0),axis=1))<.06
                else:
                    stream=str(uuid.uuid4());pump(.6);wait_phase('manual_resume_required');constant_tail()
                    expect_prompt('已中断。')
                    commands.publish(String(data=json.dumps({'paused':False})));wait_phase('playing',6)
                    pump(.9);expect_prompt('已恢复。')
                commands.publish(String(data=json.dumps({'paused':False})));pump(.4);expect_unchanged()
                print(json.dumps({'passed':True,'references':len(refs),'retarget_config':retarget_config,
                    'voice':voice,'auto_resume':auto_resume,'prompts':expected,
                    'auto_max_aligned_step_m':auto_max_step,
                    'outage_drift_m':outage_drift,'outage_turn_rad':outage_turn,'large_outage_drift_m':large_outage_drift,
                    'resume_translation_drift_m':float(resume_drift),'resume_turn_drift_m':turn_drift,'resume_turn_error_rad':turn_error,
                    'checks':['body_and_grasp_hold','small_recovery',
                        'large_auto_recovery' if auto_resume=='enabled' else 'large_manual_gate',
                        'explicit_resume','pause_resume_reanchor','post_resume_motion',
                        'auto_stream_and_clock_recovery' if auto_resume=='enabled' else 'reconnect_gate']}))
            except Exception:
                print(log_path.read_text()[-7000:],file=sys.stderr);raise
            finally:
                child.send_signal(signal.SIGINT)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait()
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main(*sys.argv[1:])

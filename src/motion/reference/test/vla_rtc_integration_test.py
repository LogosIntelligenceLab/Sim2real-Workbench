"""RTC queue over real ROS/WebSocket boundaries, without simulator or WBC."""
import os
os.environ.update(ROS_DOMAIN_ID='222', ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import RobotReference, RobotState, HandState, PicoBody, VrInput
from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage
from vla_fixture import JOINT_NAMES, pack, unpack
from websockets.sync.server import serve
import yaml


def main(binary, workspace, horizon="29", execution="15", prefix_steps="6", hil="0"):
    bare = hil == 'body'
    if bare: os.environ['ROS_DOMAIN_ID'] = '205'
    horizon,execution,prefix_steps=map(int,(horizon,execution,prefix_steps))
    root=Path(workspace).resolve();out=root/f'out/vla_rtc_integration_{horizon}_hil{hil}';out.mkdir(parents=True,exist_ok=True)
    suffixes=['thumb_proximal_joint','thumb_metacarpal_joint','index_proximal_joint','middle_proximal_joint','ring_proximal_joint','pinky_proximal_joint']
    names=[[side+'_'+s for s in suffixes] for side in ('left','right')]
    representation='g1_revo2_chunk_xyyaw_absolute_z_stereo_left_v2'
    meta=dict(protocol='sim2real_g1_vla_v1',rtc=True,future_len=horizon,fps=30.,max_delay=14,rtc_action_shape=[1,horizon,48],state_dim=88,
        stat_key='0_'+representation,data_id=0,action_representation=representation,action_shape=[1,30,48],
        joint_names=list(JOINT_NAMES),hand_joint_names=names,
        state_layout=['q29','dq29','angular_velocity_b3','projected_gravity_b3','left_q6','left_dq6','right_q6','right_dq6'],
        action_layout=['q29','heading_xy_absolute_z3','yaw_relative_wxyz4','left_q6','right_q6'],
        image_key='observation.images.head_rgb',image_encoding='jpeg_rgb',root_z_mode='absolute',quaternion_order='wxyz',position_units='m',joint_units='rad',
        rtc_prefix_field='actions_prefix',rtc_delay_field='delay',rtc_prefix_frame='current request heading, current XY origin, absolute ground-relative Z',
        rtc_delay_units='VLA sampling frames',rtc_response_includes_prefix=True,rtc_committed_prefix='preserve all 48 fields; normalize quaternion magnitude')
    reset_config=yaml.safe_load((root/'configs/robots/g1/reference.yaml').read_text())['standing_pose']
    seed=np.asarray([reset_config['joint_pos'][name] for name in JOINT_NAMES],dtype=np.float32)
    calls=[];failures=[];preserved_hands=[]
    def handler(ws):
        try:
            for raw in ws:
                request=unpack(raw);rid=request['request_id']
                if request['type']=='metadata':
                    ws.send(pack(dict(type='metadata',request_id=rid,ok=True,metadata=meta)));continue
                p=request['payload'];state=np.asarray(p['state'],np.float32);assert state.shape==(1,1,88)
                assert np.allclose(state[0,0,:29],seed)
                if bare: assert np.allclose(state[0,0,64:],0.)
                assert isinstance(p['batch_images'][0][0],bytes) and p['rtc'] and np.asarray(p['anchor_action']).shape==(1,1,48) and 'fps' not in p and p['action_representation']==representation
                prefix=np.asarray(p.get('actions_prefix',np.empty((1,0,48))),np.float32);delay=p['delay']
                assert prefix.shape==(1,delay,48) and isinstance(delay,int) and 0<=delay<=prefix_steps
                if delay:
                    np.testing.assert_allclose(np.linalg.norm(prefix[:,:,32:36],axis=-1),1,atol=1e-5)
                    preserved_hands.append(not np.allclose(prefix[0,:,36:42],state[0,0,64:70]))
                task=p['instructions'][0];calls.append(dict(time=time.monotonic(),task=task,delay=delay))
                count=len(calls);time.sleep(.55 if task in ('slow','handover_late') else .06)
                a=np.zeros((1,horizon,48),dtype='<f4');a[:,:,:29]=seed
                a[0,:,0]+=(count*50+np.arange(1,horizon+1))*.0001
                a[0,:,29]=np.arange(1,horizon+1)*.001;a[0,:,30]=np.arange(1,horizon+1)*.0002;a[0,:,31]=.81
                yaw=np.arange(1,horizon+1)*.002;a[0,:,32]=np.cos(yaw/2);a[0,:,35]=np.sin(yaw/2)
                a[0,:,36:42]=state[0,0,64:70];a[0,:,42:48]=state[0,0,76:82]
                a[:,:delay]=prefix
                if task=='bad_prefix' and delay:a[0,0,47]+=.02
                if task=='nan_tail':a[0,-1,0]=np.nan
                ws.send(pack(dict(type='inference_result',request_id=rid,ok=True,data=dict(actions=a,fps=30.,delay=delay,time_offsets_s=np.arange(1,horizon+1,dtype=np.float32)/30))))
        except Exception as error:
            if not type(error).__name__.startswith('ConnectionClosed'):failures.append(repr(error))
    # Reserve a port without listening. Sensor observations are live before the server.
    listener=socket.socket()
    listener.bind(('127.0.0.1',0))
    server=None
    config=yaml.safe_load((root/'configs/robots/g1/inference/robot.yaml').read_text())
    config.update(enable_rtc=True,rtc_execution_steps=execution,rtc_prefix_steps=prefix_steps,state_format='robot_state',state_topic='/rtc_test/state',host='127.0.0.1',port=listener.getsockname()[1],timeout_s=1.)
    path=out/'rtc.yaml';path.write_text(yaml.safe_dump(config))
    rclpy.init();node=rclpy.create_node('vla_rtc_integration');refs=[];states=[]
    node.create_subscription(RobotReference,'/rtc_test/robot/reference',lambda m:refs.append((time.monotonic(),m)),256)
    node.create_subscription(String,'/rtc_test/reference/status',lambda m:states.append(json.loads(m.data)),32)
    body=node.create_publisher(RobotState,config['state_topic'],qos_profile_sensor_data)
    hands=[] if bare else [node.create_publisher(HandState,t,qos_profile_sensor_data) for t in config['hand_topics']]
    control=node.create_publisher(String,'/rtc_test/reference/command',8)
    image_pub=node.create_publisher(CompressedImage,config['image_topic'],qos_profile_sensor_data)
    fresh=True;hand_value=.25;human=False;controllers=False;human_sequence=0;human_stream=str(uuid.uuid4())
    human_pub=node.create_publisher(PicoBody,'/pico/body_raw',8)
    vr_pub=node.create_publisher(VrInput,'/pico/controllers',8)
    sys.path.insert(0,str(root/'src/motion/retarget/test'))
    from human_fixture import body as human_fixture
    from scipy.spatial.transform import Rotation
    human_names=json.loads((root/'configs/robots/g1/retarget/gmr.json').read_text())['body_joint_names']
    human_poses=np.asarray(human_fixture(0));human_poses[:,:3]=human_poses[:,[0,2,1]]*[1,1,-1]
    human_poses[:,3:]=(Rotation.from_euler('x',-90,degrees=True)*Rotation.from_quat(human_poses[:,3:])).as_quat()
    def pump(seconds):
        nonlocal human_sequence
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if fresh:
                stamp=node.get_clock().now().to_msg();im=CompressedImage();im.header.stamp=stamp;im.format='jpeg';im.data=b'fixture';image_pub.publish(im);m=RobotState();m.header.stamp=stamp;m.robot='g1';m.source_kind='simulator'
                m.joint_names=list(JOINT_NAMES);m.joint_pos=seed.tolist();m.joint_vel=[0.]*29;m.root_quat_wxyz[0]=1.;body.publish(m)
                for side in range(len(hands)):
                    h=HandState();h.header.stamp=stamp;h.name=('left_hand','right_hand')[side];h.joint_names=names[side]
                    h.joint_pos=[hand_value]*6;h.joint_vel=[0.]*6;hands[side].publish(h)
            if human or controllers:
                human_sequence+=1;stamp=node.get_clock().now().to_msg();mono=time.monotonic_ns()
                if human:
                    raw=PicoBody();raw.header.stamp=stamp;raw.header.frame_id='pico_sdk_unity'
                    raw.stream_id=human_stream;raw.sequence=human_sequence;raw.sample_timestamp_ns=raw.body_timestamp_ns=mono
                    raw.joint_names=human_names;raw.joint_poses=human_poses.flatten().tolist();human_pub.publish(raw)
                if controllers:
                    vr=VrInput();vr.header.stamp=stamp;vr.stream_id=human_stream;vr.sequence=human_sequence
                    vr.sample_timestamp_ns=vr.read_timestamp_ns=mono;vr.left_valid=vr.right_valid=True
                    vr.left_trigger=.8;vr.right_trigger=.7;vr_pub.publish(vr)
            rclpy.spin_once(node,timeout_sec=.005)
            if process.poll() is not None:raise AssertionError((out/'node.log').read_text())
    def until(predicate,timeout=12):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            pump(.025)
            if predicate():return
        raise AssertionError(states[-1] if states else 'No RTC status')
    def send(**command):
        control.publish(String(data=json.dumps(command)));pump(.1)
    log=(out/'node.log').open('w')
    process=subprocess.Popen([binary,'--config',str(root/'configs/robots/g1/reference.yaml'),'--initial-mode','retarget' if hil!='0' else 'vla','--target','robot',*(['--body-only'] if bare else []),
        '--retarget-config',str(root/'configs/robots/g1/retarget/gmr.json'),'--actual-human-height','1.8','--min-link-height-align-strategy','none',
        '--vla-config',str(path),'--output-namespace','/rtc_test','--instruction','normal','--no-viewer','--no-voice-prompts'],stdout=log,stderr=subprocess.STDOUT)
    try:
        def handover(destination,request_id):
            current=states[-1]
            command=dict(handover=destination,request_id=request_id,stream_id=current['stream_id'],expected_epoch=current['epoch'],expected_mode=current['mode'],expires_ns=time.time_ns()+1_000_000_000)
            control.publish(String(data=json.dumps(command)))
            until(lambda:states[-1].get('handover',{}).get('request_id')==request_id)
            return command
        if hil!='0':
            until(lambda:states and states[-1]['handover_ready'] and control.get_subscription_count()==1)
            assert states[-1]['mode']=='retarget' and not refs
            handover('vla','cold-inference')
            assert states[-1]['handover']['phase']=='waiting'
            handover('retarget','cold-teleop')
            assert states[-1]['mode']=='retarget' and not refs
            handover('vla','cold-retry')
        until(lambda:states and states[-1].get('vla',{}).get('requests',0)>=2)
        assert not refs and states[-1]['holding'] and states[-1]['history_frames']==0
        assert states[-1]['mode']=='vla' and not states[-1]['vla_reset_ready']
        stream=states[-1]['stream_id']
        listener.listen()
        server=serve(handler,sock=listener,compression=None,max_size=16*1024*1024)
        threading.Thread(target=server.serve_forever,daemon=True).start()
        until(lambda:states[-1]['vla']['completed']>=8)
        assert states[-1]['stream_id']==stream and refs
        if hil!='0':assert states[-1]['handover']['phase']=='applied'
        assert not failures,failures
        normal=list(refs);normal_calls=list(calls)
        assert any(c['delay']>0 for c in normal_calls)
        assert np.median(np.diff([c['time'] for c in normal_calls]))<execution/30+.2,'Client still waits for complete chunks'
        tokens=[round((m.joint_pos[0]-float(seed[0]))/.0001) for _,m in normal]
        changes=[v for i,v in enumerate(tokens) if not i or v!=tokens[i-1]]
        assert all(a<b for a,b in zip(changes,changes[1:])),changes
        assert states[-1]['vla']['fps']==30 and states[-1]['vla']['horizon']==horizon
        assert max(c['delay'] for c in normal_calls)==prefix_steps
        assert execution/30-.06<np.median(np.diff([c['time'] for c in normal_calls])[1:])<execution/30+.06
        active=[m for _,m in normal if abs(m.joint_pos[0]-float(seed[0]))>.00005]
        assert active and all(abs(m.root_pos_w[2]-.81)<1e-6 for m in active)
        if hil!='0':
            stream=states[-1]['stream_id']
            send(instruction='handover_late')
            until(lambda:calls[-1]['task']=='handover_late')
            take=handover('retarget','human-takeover')
            held=refs[-1][1];start=len(refs);pump(.3)
            assert states[-1]['mode']=='vla' and states[-1]['handover']['phase']=='waiting'
            assert all(tuple(m.joint_pos)==tuple(held.joint_pos) for _,m in refs[start:]),'Old RTC/late result executed after takeover'
            human=True;pump(.6)
            if not bare:
                assert states[-1]['mode']=='vla' and '双手' in states[-1]['holding_reason']
                controllers=True
            until(lambda:states[-1]['handover']['phase']=='applied')
            assert states[-1]['mode']=='retarget' and states[-1]['control_source']=='retarget'
            applied=states[-1]['handover'];first=next(m for _,m in refs if m.sequence==applied['applied_sequence'])
            np.testing.assert_allclose(first.joint_pos,held.joint_pos,atol=1e-6)
            for a,b in zip(first.hands,held.hands):np.testing.assert_allclose(a.joint_pos,b.joint_pos,atol=1e-6)
            if not bare: assert any(not np.allclose(a.joint_pos,b.joint_pos) for a,b in zip(refs[-1][1].hands,held.hands))
            epoch=states[-1]['epoch'];control.publish(String(data=json.dumps(take)));pump(.3)
            assert states[-1]['epoch']==epoch,'Retry restarted handover'
            # Stay on the last human reference until a new (deliberately slow) VLA result.
            count=len(calls);give=handover('vla','return-policy');pump(.15)
            assert states[-1]['mode']=='retarget' and states[-1]['handover']['phase']=='waiting'
            until(lambda:states[-1]['handover']['phase']=='applied')
            assert states[-1]['mode']=='vla' and calls[count]['delay']==0
            index=next(i for i,(_,m) in enumerate(refs) if m.sequence==states[-1]['handover']['applied_sequence'])
            before,after=refs[index-1][1],refs[index][1]
            np.testing.assert_allclose(before.joint_pos,after.joint_pos,atol=1e-6)
            np.testing.assert_allclose(before.root_pos_w,after.root_pos_w,atol=1e-6)
            for a,b in zip(before.hands,after.hands):
                np.testing.assert_allclose(a.joint_pos,b.joint_pos,atol=1e-6)
            assert len({m.stream_id for _,m in refs})==1 and states[-1]['stream_id']==stream
            assert all(a[1].sequence<b[1].sequence for a,b in zip(refs,refs[1:]))
            # A stale operator view cannot cancel the now-active policy.
            stale={**take,'request_id':'stale-takeover','expires_ns':time.time_ns()+1_000_000_000}
            epoch=states[-1]['epoch'];control.publish(String(data=json.dumps(stale)));pump(.2)
            assert states[-1]['epoch']==epoch and states[-1]['requested_mode']=='vla'
            send(instruction='normal')
        if bare:
            assert not failures and all(not m.hands for _,m in refs)
            return
        hand_value=.4;until(lambda:any(preserved_hands))
        send(paused=True);until(lambda:states[-1]['paused']);begin=len(refs);count=len(calls);pump(.5)
        assert len(calls)==count and len(refs)-begin>15
        assert len({tuple(m.joint_pos) for _,m in refs[begin:]})==1
        # Reset with RTC work in flight: discard the old queue and keep the
        # current world XY/heading throughout the standing transition.
        send(instruction='slow',paused=False);until(lambda:calls[-1]['task']=='slow')
        held=refs[-1][1];begin=len(refs);count=len(calls);rid='rtc-reset-'+str(time.monotonic_ns())
        send(reset_vla=True,request_id=rid,stream_id=states[-1]['stream_id'],expires_ns=time.time_ns()+1_000_000_000)
        until(lambda:states[-1].get('vla_reset_request_id')==rid)
        assert states[-1]['paused'] and states[-1]['vla_reset_in_progress']
        reset_sequence=states[-1]['sequence']-1
        until(lambda:any(m.sequence==reset_sequence for _,m in refs))
        held=next(m for _,m in refs if m.sequence==reset_sequence)
        until(lambda:not states[-1]['vla_reset_in_progress'])
        assert len(calls)==count and not states[-1]['vla']['playing']
        reset_config=yaml.safe_load((root/'configs/robots/g1/reference.yaml').read_text())['standing_pose']
        np.testing.assert_allclose(refs[-1][1].joint_pos,[reset_config['joint_pos'][name] for name in JOINT_NAMES],atol=1e-6)
        def yaw(m):
            w,x,y,z=m.root_quat_wxyz
            return np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
        transition=[m for _,m in refs[begin:] if m.sequence>=reset_sequence]
        for m in transition:
            np.testing.assert_allclose(m.root_pos_w[:2],held.root_pos_w[:2],atol=1e-7,rtol=0)
            assert abs(np.remainder(yaw(m)-yaw(held)+np.pi,2*np.pi)-np.pi)<1e-6
        assert np.max(np.abs(np.diff(np.asarray([held.joint_pos]+[m.joint_pos for m in transition]),axis=0)))<.08
        send(instruction='changed',paused=False);until(lambda:any(c['task']=='changed' for c in calls))
        assert next(c for c in calls if c['task']=='changed')['delay']==0
        until(lambda:states[-1]['vla']['completed']>=10)
        send(paused=True);send(instruction='slow',paused=False);begin=len(refs)
        until(lambda:any(c['task']=='slow' for c in calls))
        until(lambda:states[-1]['vla']['deadline_misses']>=1)
        send(paused=True);send(instruction='bad_prefix',paused=False)
        until(lambda:'changed the committed prefix' in states[-1]['vla']['error'])
        send(paused=True);send(instruction='nan_tail',paused=False);begin=len(refs)
        until(lambda:'Nonfinite' in states[-1]['vla']['error'])
        assert len({tuple(m.joint_pos) for _,m in refs[begin:]})==1,'Invalid unused tail leaked a valid prefix'
        send(paused=True);meta['rtc_response_includes_prefix']=False;count=len(calls);send(paused=False)
        until(lambda:'Incompatible' in states[-1]['vla']['error']);assert len(calls)==count
        send(paused=True);meta['rtc_response_includes_prefix']=True
        meta['future_len']=execution+prefix_steps-1
        meta['rtc_action_shape']=[1,meta['future_len'],48]
        count=len(calls);send(paused=False)
        until(lambda:'exceed server max_delay or horizon' in states[-1]['vla']['error'])
        assert len(calls)==count,'Overlong queue reached inference'
        send(paused=True);meta['future_len']=horizon;meta['rtc_action_shape']=[1,horizon,48]
        fresh=False;pump(.4);send(instruction='normal',paused=False);count=len(calls);pump(.4)
        assert len(calls)==count and 'observation' in states[-1]['vla']['error']
        fresh=True;before=states[-1]['vla']['completed'];until(lambda:states[-1]['vla']['completed']>before)
        assert not failures,failures
        dt=np.diff([m.sample_timestamp_ns for _,m in refs])/1e9
        assert .018<np.median(dt)<.022 and dt.max()<.15
        summary=dict(requests=len(calls),completed=states[-1]['vla']['completed'],max_prefix=max(c['delay'] for c in calls),
            median_period_s=float(np.median(dt)),max_period_s=float(dt.max()),checks=['asynchronous refill',f'future{horizon} 30Hz, execution{execution}/prefix{prefix_steps}','absolute Z',
            'no prefix replay','committed hands preserved','pause holds','reset smoothly stands with fixed XY/yaw','reset cancels in-flight RTC','reset resume has no prefix','instruction clears prefix','expired suffix discarded',
            'corrupt prefix rejected','invalid tail atomic rejection','bad RTC metadata rejected','server horizon enforced before inference','stale observations and recovery'])
        (out/'result.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait();raise AssertionError('RTC shutdown did not cancel network work')
        log.close()
        if server:server.shutdown()
        listener.close();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main(*sys.argv[1:])

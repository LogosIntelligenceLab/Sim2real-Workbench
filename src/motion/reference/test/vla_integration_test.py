"""Native VLA protocol, chunk clock, hold and cancellation; isolated ROS domain."""
import os
os.environ.update(ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from unitree_hg.msg import LowState
from robot_interfaces.msg import HandState, RobotReference, RobotState
from std_msgs.msg import String
from vla_fixture import JOINT_NAMES, pack, unpack
from websockets.sync.server import serve
import yaml


def main(binary, root, protocol='sim2real_g1_vla_v1', state_format='lowstate', input_source='vr', views='1'):
    multi=views=='3'
    body_only=views=='body'
    target='simulator' if body_only else 'robot'
    ns='/vla_test'+('/sim' if body_only else '')
    root=Path(root).resolve();out=root/'out/g1_vla_integration';out=out if input_source=='vr' else root/'out/mode-input/vla-body';out.mkdir(parents=True,exist_ok=True)
    if multi:out=root/'out/g1_vla_multiview_integration';out.mkdir(parents=True,exist_ok=True)
    suffixes=['thumb_proximal_joint','thumb_metacarpal_joint','index_proximal_joint','middle_proximal_joint','ring_proximal_joint','pinky_proximal_joint']
    names=[[f'{side}_{s}' for s in suffixes] for side in ('left','right')]
    representation='g1_revo2_chunk_xyyaw_absolute_z_stereo_left_v2'
    metadata=dict(protocol='sim2real_g1_vla_v1',root_z_mode='absolute',stat_key='0_'+representation,data_id=0,action_representation=representation,state_dim=88,action_shape=[1,30,48],fps=30,joint_names=list(JOINT_NAMES),hand_joint_names=names,state_layout=['q29','dq29','angular_velocity_b3','projected_gravity_b3','left_q6','left_dq6','right_q6','right_dq6'],action_layout=['q29','heading_xy_absolute_z3','yaw_relative_wxyz4','left_q6','right_q6'],image_key='observation.images.head_rgb',image_encoding='jpeg_rgb',position_units='m',joint_units='rad',quaternion_order='wxyz')
    if multi:metadata['image_keys']=['observation.images.head_rgb','observation.images.left_wrist_rgb','observation.images.right_wrist_rgb']
    reset_config=yaml.safe_load((root/'configs/robots/g1/reference.yaml').read_text())['standing_pose']
    reset_q=[reset_config['joint_pos'][name] for name in JOINT_NAMES]
    seed=np.asarray(reset_q,dtype=np.float32)
    def yaw(m):
        w,x,y,z=m.root_quat_wxyz
        return np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z))
    calls=[];failures=[];responses=[]
    def handler(ws):
        try:
            for raw in ws:
                request=unpack(raw);kind=request['type'];rid=request['request_id']
                if kind=='metadata':
                    ws.send(pack(dict(type=kind,request_id=rid,ok=True,metadata=metadata)));continue
                p=request['payload'];task=p['instructions'][0];calls.append((time.monotonic(),task))
                state=np.asarray(p['state']);assert state.shape==(1,1,88)
                assert np.allclose(state[0,0,:29],seed)
                if state_format=='robot_state':assert np.allclose(state[0,0,29:58],np.arange(29)*.01)
                assert np.allclose(state[0,0,58:64],[.1,-.2,.3,0,0,-1] if state_format=='robot_state' else [0,0,0,0,0,-1])
                if body_only:assert np.allclose(state[0,0,64:],0.)
                else:assert np.allclose(state[0,0,64:70],.3)
                assert isinstance(p['batch_images'][0][0],bytes)
                if multi:
                    assert p['batch_image_keys']==[metadata['image_keys']]
                    assert p['batch_images'][0]==[b'jpeg-fixture',b'jpeg-left',b'jpeg-right']
                else:assert len(p['batch_images'][0])==1
                assert p['stat_key']==metadata['stat_key']
                time.sleep(2.5 if task in ('slow','timeout') else .45)
                a=np.zeros((1,30,48),np.float32);a[0,:,:29]=seed
                a[0,:,0]+=np.arange(1,31)*.001;a[0,:,31]=np.arange(30)*.0001;a[0,:,32]=1;a[0,:,36:]=.3+np.arange(30)[:,None]*.0001
                a[0,:,31]+=.81
                a[0,:,29]=np.arange(1,31)*.001;a[0,:,30]=np.arange(1,31)*.0002
                angle=np.arange(1,31)*.002;a[0,:,32]=np.cos(angle/2);a[0,:,35]=np.sin(angle/2)
                if task=='invalid':a[0,29,0]=np.nan
                if task=='clipped':
                    a[0,:,14]=.5446;a[0,:,3]=-.10004;a[0,:,36]=-.0465;a[0,:,43]=1.54
                if task=='zero_quat':a[0,29,32:36]=0
                if task=='bad_shape':a=a[:,:29]
                ws.send(pack(dict(type='inference_result',request_id=rid,ok=True,data={'actions':a})))
                responses.append((time.monotonic(),task))
        except Exception as e:
            if not type(e).__name__.startswith('ConnectionClosed'):failures.append(repr(e))
    server=serve(handler,'127.0.0.1',0,compression=None,max_size=16*1024*1024)
    port=server.socket.getsockname()[1];thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    vc=yaml.safe_load((root/'configs/robots/g1/inference'/f'{target}.yaml').read_text());vc.update(enable_rtc=False,protocol=protocol,host='127.0.0.1',port=port,timeout_s=1.)
    vc['state_format']=state_format
    if state_format=='robot_state':vc['state_topic']='/sim/robot/state'
    if body_only:
        out=root/'out/g1_vla_body_sim_integration';out.mkdir(parents=True,exist_ok=True)
        vc['image_topic']='/sim/camera/head_rgb/image_raw/compressed'
    path=out/'vla.yaml';path.write_text(yaml.safe_dump(vc))
    rclpy.init();node=rclpy.create_node('vla_integration_test');refs=[];states=[]
    node.create_subscription(RobotReference,'/vla_test/robot/reference',lambda m:refs.append((time.monotonic(),m)),256)
    node.create_subscription(String,ns+'/reference/status',lambda m:states.append(json.loads(m.data)),32)
    command=node.create_publisher(String,ns+'/reference/command',8)
    image_pub=node.create_publisher(CompressedImage,vc['image_topic'],qos_profile_sensor_data)
    state_pub=node.create_publisher(RobotState if state_format=='robot_state' else LowState,vc['state_topic'],qos_profile_sensor_data)
    hand_pubs=[node.create_publisher(HandState,t,qos_profile_sensor_data) for t in vc['hand_topics']] if not body_only else []
    wrist_pubs=[node.create_publisher(CompressedImage,t,qos_profile_sensor_data) for t in ['/camera/left_wrist_rgb/image_raw/compressed','/camera/right_wrist_rgb/image_raw/compressed']] if multi else []
    wrists_fresh=True
    fresh=True
    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if fresh:
                stamp=node.get_clock().now().to_msg()
                if image_pub:
                    im=CompressedImage();im.header.stamp=stamp;im.format='jpeg';im.data=b'jpeg-fixture';image_pub.publish(im)
                if wrists_fresh:
                    for i,pub in enumerate(wrist_pubs):
                        im=CompressedImage();im.header.stamp=stamp;im.format='jpeg';im.data=[b'jpeg-left',b'jpeg-right'][i];pub.publish(im)
                if state_format=='robot_state':
                    low=RobotState();low.header.stamp=stamp;low.robot='g1';low.source_kind='simulator'
                    low.joint_names=list(reversed(JOINT_NAMES));low.joint_pos=seed[::-1].tolist()
                    low.joint_vel=(np.arange(29)*.01)[::-1].astype(np.float32).tolist();low.root_quat_wxyz[0]=1.
                    low.base_ang_vel_b=[.1,-.2,.3]
                else:
                    low=LowState();low.imu_state.quaternion[0]=1.
                    for i,q in enumerate(seed):low.motor_state[i].q=float(q)
                state_pub.publish(low)
                for i in range(len(hand_pubs)):
                    hand=HandState();hand.header.stamp=stamp;hand.name=('left_hand','right_hand')[i];hand.joint_names=names[i];hand.joint_pos=[.3]*6;hand.joint_vel=[0.]*6;hand_pubs[i].publish(hand)
            rclpy.spin_once(node,timeout_sec=.01)
            if process.poll() is not None:raise AssertionError((out/'node.log').read_text())
    def send(**values):
        command.publish(String(data=json.dumps(values)));pump(.15)
    def until(predicate,seconds=25):
        end=time.monotonic()+seconds
        while not predicate() and time.monotonic()<end:pump(.05)
        assert predicate(),states[-3:]
    log=(out/'node.log').open('w')
    process=subprocess.Popen([binary,'--config',str(root/'configs/robots/g1/reference.yaml'),'--initial-mode','vla','--target',target,*(['--body-only'] if body_only else []),'--vla-config',str(path),'--output-namespace','/vla_test','--instruction','' if body_only else 'WBC Imitation','--no-viewer','--no-voice-prompts','--input-source',input_source,'--retarget-config',str(root/'configs/robots/g1/retarget'/'gmr.json')],stdout=log,stderr=subprocess.STDOUT)
    try:
        if body_only:
            until(lambda:len(calls)>=2)
            assert calls[0][1]=='',calls[0]
            assert not failures,failures
            assert refs and all(m.asset=='g1_29dof' and not m.hands for _,m in refs)
            assert any(.80999<=m.root_pos_w[2]<=.81291 and not np.allclose(m.joint_pos,seed) for _,m in refs)
            send(instruction='updated simulator prompt')
            until(lambda:calls[-1][1]=='updated simulator prompt')
            stream=states[-1]['stream_id']
            send(prompt_schedule=dict(action='start', request_id='frames-test', stream_id=stream,
                                      mode='frames', prompts=['frames prompt']))
            assert 'requires RTC' in states[-1]['prompt_schedule']['error']
            prompts=['first wall prompt','second wall prompt']
            send(prompt_schedule=dict(action='start', request_id='wall-test', stream_id=stream,
                                      mode='wall', prompts=prompts))
            until(lambda:states[-1]['prompt_schedule']['phase']=='finished')
            batch=states[-1]['prompt_schedule']
            assert batch['published_frames']==60 and batch['last_request_line']==2 and not batch['error'],batch
            assert [task for _,task in calls if task in prompts]==prompts,calls
            first_reply=next(t for t,task in responses if task==prompts[0])
            second_request=next(t for t,task in calls if task==prompts[1])
            assert second_request-first_reply>=.98,(first_reply,second_request)
            count=len(calls);pump(.6)
            assert len(calls)==count and not failures,failures
            return
        until(lambda:len(calls)>=11)
        assert not failures,failures
        # Every completed chunk has all 30 values in order; repeated ROS ticks are allowed.
        changes=[]
        for _,m in refs:
            value=round((m.joint_pos[0]-float(seed[0]))/.001)
            if not changes or changes[-1]!=value:changes.append(value)
            assert len(m.hands)==2 and all(h.valid and len(h.joint_pos)==6 and h.sample_timestamp_ns==m.sample_timestamp_ns for h in m.hands)
        assert changes[:301]==[0]+list(range(1,31))*10,changes
        active=[m for _,m in refs if abs(m.joint_pos[0]-float(seed[0]))>.0005]
        assert active and all(.80999<=m.root_pos_w[2]<=.81291 for m in active)
        for request,reply in zip(calls[1:11],responses[:10]):assert request[0]-reply[0]>=.98,(request,reply)
        stamps=np.array([m.sample_timestamp_ns for _,m in refs]);dt=np.diff(stamps)/1e9
        assert np.all(dt>0) and .018<np.median(dt)<.022 and dt.max()<.15,dt.max()
        send(paused=True);before=len(refs);count=len(calls);pump(.8)
        assert len(calls)==count and len(refs)-before>30
        assert len({tuple(m.joint_pos) for _,m in refs[before:]})==1
        # Never accept a server with a different coordinate contract.
        for key,bad in [('protocol','unknown'), ('root_z_mode','relative'),
                        ('action_representation','g1_revo2_chunk_yaw_relative_stereo_left_v1')]:
            old=metadata[key];metadata[key]=bad
            send(paused=False);count=len(calls)
            until(lambda:'Incompatible' in states[-1]['vla']['error'])
            assert len(calls)==count
            send(paused=True);metadata[key]=old
        send(instruction='slow',paused=False);until(lambda:calls[-1][1]=='slow')
        send(paused=True);before=len(refs);count=len(calls);pump(2.7)
        assert len(calls)==count and len({tuple(m.joint_pos) for _,m in refs[before:]})==1
        # Reset posture in place, cancel old work, and hold until resumed.
        def reset_reference():
            rid='reset-'+str(time.monotonic_ns())
            requested=refs[-1][1];count=len(calls)
            send(reset_vla=True,request_id=rid,stream_id=states[-1]['stream_id'],expires_ns=time.time_ns()+1_000_000_000)
            until(lambda:states[-1].get('vla_reset_request_id')==rid)
            assert states[-1]['paused'] and states[-1]['vla_reset_ready'] and states[-1]['vla_reset_in_progress']
            # The publisher can advance while a reset command is in transit.
            source=states[-1]['vla_reset_source_sequence']
            assert source>=requested.sequence
            until(lambda:refs[-1][1].sequence>source)
            begin=next(i+1 for i,(_,m) in enumerate(refs) if m.sequence==source and m.stream_id==requested.stream_id)
            start=refs[begin-1][1]
            epoch=states[-1]['epoch']
            send(reset_vla=True,request_id=rid,stream_id=states[-1]['stream_id'],expires_ns=time.time_ns()+1_000_000_000)
            assert states[-1]['epoch']==epoch,'Duplicate reset restarted the transition'
            send(paused=False)
            assert states[-1]['paused'] and len(calls)==count,'Resume interrupted reset'
            until(lambda:not states[-1]['vla_reset_in_progress'])
            transition=[m for _,m in refs[begin:]]
            assert len(transition)>50
            for m in transition:
                np.testing.assert_allclose(m.root_pos_w[:2],start.root_pos_w[:2],atol=1e-7,rtol=0)
                assert abs(np.remainder(yaw(m)-yaw(start)+np.pi,2*np.pi)-np.pi)<1e-6
                assert m.stream_id==start.stream_id
            steps=np.diff(np.asarray([start.joint_pos]+[m.joint_pos for m in transition]),axis=0)
            assert np.max(np.abs(steps))<.08,'Reset jumped directly to the standing pose'
            if not np.allclose(start.joint_pos,reset_q):
                assert any(not np.allclose(m.joint_pos,start.joint_pos) and not np.allclose(m.joint_pos,reset_q) for m in transition)
            else:
                assert all(np.allclose(m.joint_pos,reset_q) for m in transition)
            initial=refs[0][1];before=len(refs);count=len(calls);pump(.5)
            assert len(calls)==count and len(refs)-before>15
            for _,m in refs[before:]:
                assert np.allclose(m.joint_pos,reset_q)
                assert abs(m.root_pos_w[2]-reset_config['root_height'])<1e-6
                assert abs(m.root_quat_wxyz[1])+abs(m.root_quat_wxyz[2])<1e-6
                assert [list(h.joint_pos) for h in m.hands]==[list(h.joint_pos) for h in initial.hands]
            return rid
        assert not np.allclose(refs[-1][1].root_pos_w,refs[0][1].root_pos_w)
        reset_reference()
        send(instruction='slow',paused=False);until(lambda:states[-1]['vla']['in_flight'])
        reset_reference();before=len(refs);count=len(calls);pump(2.7)
        assert len(calls)==count and all(np.allclose(m.joint_pos,reset_q) for _,m in refs[before:])
        completed=states[-1]['vla']['completed']
        send(instruction='WBC Imitation',paused=False);until(lambda:states[-1]['vla']['completed']>completed)
        until(lambda:not np.allclose(refs[-1][1].joint_pos,seed))
        reset_reference()
        send(instruction='WBC Imitation',paused=False);until(lambda:states[-1]['vla']['completed']>completed+1)
        # The client accepts finite body/hand overshoot and publishes clipped
        # references; the complete chunk must still reach its final frame.
        send(paused=True);send(instruction='clipped',paused=False);begin=len(refs)
        until(lambda:any(abs(m.joint_pos[0]-float(seed[0])-.030)<1e-5 and abs(m.joint_pos[14]-.52)<1e-6 for _,m in refs[begin:]))
        clipped=[m for _,m in refs[begin:] if abs(m.joint_pos[14]-.52)<1e-6]
        assert clipped,states[-1]
        for m in clipped:
            assert abs(m.joint_pos[3]+.087267)<1e-6
            assert m.hands[0].joint_pos[0]==0.
            assert abs(m.hands[1].joint_pos[1]-1.5184)<1e-6
        # A bad tail must reject the entire chunk; no valid prefix may leak out.
        for task in ('invalid','zero_quat','bad_shape','timeout'):
            send(paused=True);send(instruction=task,paused=False);before=len(refs)
            until(lambda:calls[-1][1]==task)
            pump(1.2 if task=='timeout' else .65)
            assert len({tuple(m.joint_pos) for _,m in refs[before:]})==1,task
            assert states[-1]['vla']['error'] not in ('','waiting_for_inference'),states[-1]
        if multi:
            send(paused=True);send(instruction='WBC Imitation');wrists_fresh=False;pump(.5);count=len(calls);send(paused=False);pump(1.5)
            assert len(calls)==count and 'Missing/stale VLA camera' in states[-1]['vla']['error'],states[-1]
            wrists_fresh=True;until(lambda:len(calls)>count)
        send(paused=True);send(instruction='WBC Imitation');fresh=False;pump(.5);send(paused=False);count=len(calls);before=len(refs);pump(.6)
        assert len(calls)==count and len(refs)-before>20
        assert 'observation' in states[-1]['vla']['error']
        fresh=True;until(lambda:states[-1]['vla']['completed']>=12)
        assert not failures,failures
        summary=dict(protocol=protocol,references=len(refs),requests=len(calls),completed=states[-1]['vla']['completed'],median_period_s=float(np.median(dt)),max_period_s=float(dt.max()),checks=['30 ordered frames','no prefetch','hold50Hz','pause cancels pending','reset smoothly stands in place with fixed XY/yaw','reset restores initial hands','reset cancels in-flight inference','reset holds without new requests','reset blocks early resume','duplicate reset is idempotent','resume starts fresh chunk','invalid tail atomic reject','body and hand clipping','zero quaternion','bad shape','timeout','stale observation','recovery'])
        (out/'result.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=4)
        except subprocess.TimeoutExpired:process.kill();process.wait();raise AssertionError('VLA shutdown exceeded 4 seconds')
        log.close();server.shutdown();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main(*sys.argv[1:])

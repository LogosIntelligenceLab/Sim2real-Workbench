"""Native VLA protocol, chunk clock, hold and cancellation; isolated ROS domain."""
import os
os.environ.update(ROS_DOMAIN_ID='223', ROS_LOCALHOST_ONLY='0', CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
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


def main(binary, root, protocol='sim2real_g1_vla_v1', state_format='lowstate', input_source='vr', frames=50, fps=50):
    root=Path(root).resolve();out=root/'out/g1_vla_history_integration';out=out if input_source=='vr' else root/'out/mode-input/vla-body';out.mkdir(parents=True,exist_ok=True)
    suffixes=['thumb_proximal_joint','thumb_metacarpal_joint','index_proximal_joint','middle_proximal_joint','ring_proximal_joint','pinky_proximal_joint']
    names=[[f'{side}_{s}' for s in suffixes] for side in ('left','right')]
    representation='g1_revo2_chunk_xyyaw_absolute_z_stereo_left_v2'
    metadata=dict(protocol='sim2real_g1_vla_v1',root_z_mode='absolute',stat_key='0_'+representation,data_id=0,action_representation=representation,state_dim=88,action_shape=[1,frames,48],fps=fps,reference_history_len=10,joint_names=list(JOINT_NAMES),hand_joint_names=names,state_layout=['q29','dq29','angular_velocity_b3','projected_gravity_b3','left_q6','left_dq6','right_q6','right_dq6'],action_layout=['q29','heading_xy_absolute_z3','yaw_relative_wxyz4','left_q6','right_q6'],image_key='observation.images.head_rgb',image_encoding='jpeg_rgb',position_units='m',joint_units='rad',quaternion_order='wxyz')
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
                assert np.allclose(state[0,0,64:70],.3)
                assert isinstance(p['batch_images'][0][0],bytes)
                history=np.asarray(p['reference_history'],np.float32)
                stamps=p['reference_history_timestamps_ns']
                assert history.shape==(1,10,48) and len(stamps)==10
                assert np.all(np.diff(stamps)>0)
                # Match every transmitted row to the actual observed ROS publication.
                time.sleep(.04)
                by_stamp={m.sample_timestamp_ns:m for _,m in refs}
                for stamp,row in zip(stamps,history[0]):
                    m=by_stamp[stamp]
                    expected=list(m.joint_pos)+list(m.root_pos_w)+list(m.root_quat_wxyz)+[v for h in m.hands for v in h.joint_pos]
                    np.testing.assert_allclose(row,expected,atol=2e-6,rtol=0)
                assert p['fps']==[fps]
                assert p['stat_key']==metadata['stat_key']
                time.sleep(2.5 if task in ('slow','timeout') else .45)
                a=np.zeros((1,frames,48),np.float32);a[0,:,:29]=seed
                a[0,:,0]+=np.arange(1,frames+1)*.001;a[0,:,31]=np.arange(frames)*.0001;a[0,:,32]=1;a[0,:,36:]=.3+np.arange(frames)[:,None]*.0001
                a[0,:,31]+=.81
                a[0,:,29]=np.arange(1,frames+1)*.001;a[0,:,30]=np.arange(1,frames+1)*.0002
                angle=np.arange(1,frames+1)*.002;a[0,:,32]=np.cos(angle/2);a[0,:,35]=np.sin(angle/2)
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
    vc=yaml.safe_load((root/'configs/robots/g1/inference/robot.yaml').read_text());vc.update(enable_rtc=False,protocol=protocol,host='127.0.0.1',port=port,timeout_s=1.)
    vc['state_format']=state_format
    if state_format=='robot_state':vc['state_topic']='/sim/robot/state'
    path=out/'vla.yaml';path.write_text(yaml.safe_dump(vc))
    rclpy.init();node=rclpy.create_node('vla_integration_test');refs=[];states=[]
    node.create_subscription(RobotReference,'/vla_test/robot/reference',lambda m:refs.append((time.monotonic(),m)),256)
    node.create_subscription(String,'/vla_test/reference/status',lambda m:states.append(json.loads(m.data)),32)
    command=node.create_publisher(String,'/vla_test/reference/command',8)
    image_pub=node.create_publisher(CompressedImage,vc['image_topic'],qos_profile_sensor_data)
    state_pub=node.create_publisher(RobotState if state_format=='robot_state' else LowState,vc['state_topic'],qos_profile_sensor_data)
    hand_pubs=[node.create_publisher(HandState,t,qos_profile_sensor_data) for t in vc['hand_topics']]
    fresh=True
    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if fresh:
                stamp=node.get_clock().now().to_msg()
                if image_pub:
                    im=CompressedImage();im.header.stamp=stamp;im.format='jpeg';im.data=b'jpeg-fixture';image_pub.publish(im)
                if state_format=='robot_state':
                    low=RobotState();low.header.stamp=stamp;low.robot='g1';low.source_kind='simulator'
                    low.joint_names=list(reversed(JOINT_NAMES));low.joint_pos=seed[::-1].tolist()
                    low.joint_vel=(np.arange(29)*.01)[::-1].astype(np.float32).tolist();low.root_quat_wxyz[0]=1.
                    low.base_ang_vel_b=[.1,-.2,.3]
                else:
                    low=LowState();low.imu_state.quaternion[0]=1.
                    for i,q in enumerate(seed):low.motor_state[i].q=float(q)
                state_pub.publish(low)
                for i in range(2):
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
    process=subprocess.Popen([binary,'--config',str(root/'configs/robots/g1/reference.yaml'),'--initial-mode','vla','--target','robot','--vla-config',str(path),'--output-namespace','/vla_test','--instruction','WBC Imitation','--no-viewer','--no-voice-prompts','--input-source',input_source,'--retarget-config',str(root/'configs/robots/g1/retarget'/'gmr.json')],stdout=log,stderr=subprocess.STDOUT)
    try:
        until(lambda:len(calls)>=11)
        assert not failures,failures
        # Every completed chunk has all 30 values in order; repeated ROS ticks are allowed.
        changes=[]
        for _,m in refs:
            value=round((m.joint_pos[0]-float(seed[0]))/.001)
            if not changes or changes[-1]!=value:changes.append(value)
            assert len(m.hands)==2 and all(h.valid and len(h.joint_pos)==6 and h.sample_timestamp_ns==m.sample_timestamp_ns for h in m.hands)
        assert changes[:frames*10+1]==[0]+list(range(1,frames+1))*10,changes
        active=[m for _,m in refs if abs(m.joint_pos[0]-float(seed[0]))>.0005]
        assert active and all(.80999<=m.root_pos_w[2]<=.81491 for m in active)
        for request,reply in zip(calls[1:11],responses[:10]):assert request[0]-reply[0]>=.98,(request,reply)
        stamps=np.array([m.sample_timestamp_ns for _,m in refs]);dt=np.diff(stamps)/1e9
        assert np.all(dt>0) and .018<np.median(dt)<.022 and dt.max()<.15,dt.max()
        send(paused=True);before=len(refs);count=len(calls);pump(.8)
        assert len(calls)==count and len(refs)-before>30
        assert len({tuple(m.joint_pos) for _,m in refs[before:]})==1
        assert not failures,failures
        (out/'history_50hz_result.json').write_text(json.dumps(dict(passed=True,frames=frames,fps=fps,requests=len(calls),published=len(refs),history_matches_actual_publication=True)))
        print('Published history and 50Hz full-chunk integration passed')
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=4)
        except subprocess.TimeoutExpired:process.kill();process.wait();raise AssertionError('VLA shutdown exceeded 4 seconds')
        log.close();server.shutdown();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main(*sys.argv[1:])

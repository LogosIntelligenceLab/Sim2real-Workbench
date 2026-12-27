"""Compare settled UMR output before/after Planner takeover; isolated from RobotIO."""
import os
os.environ.update(ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='0',
    CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

import numpy as np
import rclpy
from robot_interfaces.msg import PicoBody, RobotReference, VrInput
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
import yaml
from replay_fixture import replay


def fixture(probe, root, assets, squat_angle=0.):
    # A neutral SMPL-H skeleton with lowered arms, expressed in PICO joint axes.
    local=np.repeat(np.eye(3)[None],52,axis=0)
    local[0]=np.array([[0,0,1],[1,0,0],[0,1,0]])
    local[16]=Rotation.from_euler('z',-1.25).as_matrix()
    local[17]=Rotation.from_euler('z',1.25).as_matrix()
    for joint in (1,2,7,8):local[joint]=Rotation.from_euler('x',-squat_angle).as_matrix()
    for joint in (4,5):local[joint]=Rotation.from_euler('x',2*squat_angle).as_matrix()
    request=dict(action='pose',local_wxyz=Rotation.from_matrix(local).as_quat()[:,[3,0,1,2]].tolist(),root=[.4,-.2,.95])
    output=subprocess.run([probe,str(assets),str(root/'src/core/description/models/g1/simulation/empty.xml')],
        input=json.dumps(request)+'\n',capture_output=True,text=True,check=True)
    joints=np.asarray(json.loads(output.stdout)['joints'])
    if squat_angle:
        neutral=fixture(probe,root,assets)
        joints[:,2]+=neutral[[7,8,10,11],1].min()-joints[[7,8,10,11],2].min()
    parents=[-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19]
    global_rot=[]
    for i,parent in enumerate(parents):
        global_rot.append(local[i] if parent<0 else global_rot[parent]@local[i])
    poses=np.zeros((24,7));poses[:22,:3]=joints[:22]
    poses[:22,3:]=(Rotation.from_matrix(np.asarray(global_rot))*Rotation.from_quat([0,1,0,0]).inv()).as_quat()
    poses[22]=poses[20];poses[23]=poses[21]
    unity=poses.copy();unity[:,:3]=poses[:,[0,2,1]]*[1,1,-1]
    unity[:,3:]=(Rotation.from_euler('x',-90,degrees=True)*Rotation.from_quat(poses[:,3:])).as_quat()
    return unity


def main(binary, probe, directory):
    root=Path(directory).resolve()
    assets=Path(os.environ.get('ROBOT_RETARGET_UMR_ASSETS',root/'checkpoints/umr-g1-smplh/manifest.json'))
    if not assets.is_file():
        print('Prepared UMR assets unavailable');return 77
    unity=fixture(probe,root,assets)
    env={**os.environ,'ROBOT_RETARGET_UMR_ASSETS':str(assets)}
    rclpy.init();node=rclpy.create_node('retarget_handover_test')
    references=[];statuses=[]
    node.create_subscription(RobotReference,'/robot/reference',references.append,128)
    node.create_subscription(String,'/sim/reference/status',lambda m:statuses.append(json.loads(m.data)),8)
    raw_pub=node.create_publisher(PicoBody,'/pico/body_raw',8)
    vr_pub=node.create_publisher(VrInput,'/pico/controllers',8)
    commands=node.create_publisher(String,'/sim/reference/command',8)
    source=str(uuid.uuid4());sequence=0;body_offset=0.
    with tempfile.TemporaryDirectory(prefix='retarget-handover-') as tmp:
        base=Path(tmp)
        config=yaml.safe_load((root/'configs/robots/g1/reference.yaml').read_text())
        config['retarget_config']=str(root/'configs/robots/g1/retarget/umr.json')
        config['planner_config']=str(replay(root,base,dx=.001))
        path=base/'reference.yaml';path.write_text(yaml.safe_dump(config))
        names=json.loads((root/'configs/robots/g1/retarget/umr.json').read_text())['body_joint_names']
        def run(initial):
            nonlocal sequence,body_offset
            references.clear();statuses.clear();body_offset=0.
            log=open(base/f'{initial}.log','w+')
            process=subprocess.Popen([binary,'--config',str(path),'--initial-mode',initial,'--no-viewer',
                '--no-voice-prompts','--actual-human-height','1.8','--min-link-height-align-strategy','none'],
                env=env,stdout=log,stderr=subprocess.STDOUT)
            def pump(seconds,moving=False,buttons=()):
                nonlocal sequence
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    sequence+=1;now=time.time_ns();mono=time.monotonic_ns()
                    raw=PicoBody();raw.stream_id=source;raw.sequence=sequence
                    raw.sample_timestamp_ns=raw.body_timestamp_ns=mono;raw.joint_names=names
                    raw.header.frame_id='pico_sdk_unity';raw.header.stamp.sec=now//10**9;raw.header.stamp.nanosec=now%10**9
                    values=unity.copy();values[:,0]+=body_offset;raw.joint_poses=values.flatten().tolist()
                    raw_pub.publish(raw)
                    vr=VrInput();vr.stream_id=source;vr.sequence=sequence
                    vr.sample_timestamp_ns=vr.read_timestamp_ns=mono;vr.header.stamp=raw.header.stamp
                    vr.left_valid=vr.right_valid=True;vr.left_axis=[0.,.15 if moving else 0.]
                    vr.right_axis=[.15 if moving else 0.,0.]
                    for button in buttons:setattr(vr,button,True)
                    vr_pub.publish(vr)
                    rclpy.spin_once(node,timeout_sec=.003);time.sleep(.008)
                    if process.poll() is not None:
                        log.flush();raise AssertionError((base/f'{initial}.log').read_text())
            def mode(target):
                commands.publish(String(data=json.dumps(dict(mode=target))))
                for _ in range(60):
                    pump(.1)
                    if statuses and statuses[-1]['mode']==target:return
                raise AssertionError(statuses[-3:])
            try:
                for _ in range(100):
                    pump(.1)
                    if len(references)>75:break
                assert len(references)>75 and statuses[-1]['mode']==initial,statuses[-3:]
                baseline=references[-1]
                if initial=='retarget':mode('planner')
                pump(1.5, moving=True)
                # Deliver the displaced pose during Planner control. Sending the
                # switch first would put the jump after takeover in the input stream.
                body_offset = 1.5
                pump(.5, moving=True)
                assert statuses[-1]['mode'] == 'planner', statuses[-1]
                mode('retarget');pump(2)
                settled=references[-1]
                assert not statuses[-1]['transitioning'] and not statuses[-1]['candidate_error'],statuses[-1]
                assert not statuses[-1]['retarget_error'] and not statuses[-1]['planner_error'],statuses[-1]
                assert len({m.stream_id for m in references})==1
                pump(.12,buttons=('left_axis_click',));pump(.2)
                assert statuses[-1]['paused'],statuses[-1]
                pump(.12,buttons=('right_axis_click',));pump(.9)
                assert not statuses[-1]['paused'] and not statuses[-1]['holding'],statuses[-1]
                assert np.max(abs(np.asarray(references[-1].joint_pos)-settled.joint_pos))<.03
                assert abs(references[-1].root_pos_w[2]-settled.root_pos_w[2])<.015
                # Subsequent human translation stays horizontal in reference_world.
                body_offset+=.2;pump(1)
                moved=references[-1]
                assert abs(moved.root_pos_w[2]-settled.root_pos_w[2])<.015,(moved.root_pos_w,settled.root_pos_w)
                return baseline,settled
            finally:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:process.kill();process.wait()
                log.close()
                end=time.monotonic()+.5
                while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
        try:
            direct,returned=run('retarget')
            _,entered=run('planner')
            for name,actual in [('return',returned),('planner-start',entered)]:
                joint_error=float(np.max(abs(np.asarray(actual.joint_pos)-direct.joint_pos)))
                height_error=abs(actual.root_pos_w[2]-direct.root_pos_w[2])
                def tilt(m):
                    q=np.asarray(m.root_quat_wxyz)[[1,2,3,0]]
                    return Rotation.from_quat(q).inv().apply([0.,0.,1.])
                tilt_error=float(np.linalg.norm(tilt(actual)-tilt(direct)))
                print(f'{name}: settled q error={joint_error:.6g} rad, height error={height_error:.6g} m, gravity error={tilt_error:.6g}')
                assert joint_error<.03 and height_error<.015 and tilt_error<.015,(name,joint_error,height_error,tilt_error)
        finally:
            node.destroy_node();rclpy.shutdown()
    return 0


if __name__=='__main__':sys.exit(main(*sys.argv[1:]))

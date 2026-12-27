"""UMR deep squats and recovery after a failed input frame, without RobotIO."""
import os
os.environ.update(ROS_DOMAIN_ID='220', ROS_LOCALHOST_ONLY='0',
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
from robot_interfaces.msg import PicoBody, RobotReference
from scipy.spatial.transform import Rotation, Slerp
from std_msgs.msg import String
from retarget_handover_test import fixture


def main(binary, probe, directory):
    # The imported helper configures its own test domain; use this test's domain.
    os.environ['ROS_DOMAIN_ID']='220'
    root=Path(directory).resolve()
    assets=root/'checkpoints/umr-g1-smplh/manifest.json'
    if not assets.is_file():return 77
    standing=fixture(probe,root,assets)
    crouching=fixture(probe,root,assets,1.7)
    rotations=[Slerp([0.,1.],Rotation.from_quat([a[3:],b[3:]])) for a,b in zip(standing,crouching)]
    invalid=standing.copy()
    invalid[[1,2,4,5,7,8],:3]=standing[0,:3]
    names=json.loads((root/'configs/robots/g1/retarget/umr.json').read_text())['body_joint_names']
    rclpy.init();node=rclpy.create_node('retarget_recovery_test')
    references=[];statuses=[]
    node.create_subscription(RobotReference,'/robot/reference',references.append,128)
    node.create_subscription(String,'/sim/reference/status',lambda m:statuses.append(json.loads(m.data)),8)
    publisher=node.create_publisher(PicoBody,'/pico/body_raw',8)
    stream=str(uuid.uuid4());sequence=0
    with tempfile.TemporaryDirectory(prefix='retarget-recovery-') as directory:
        log_path=Path(directory)/'node.log'
        with log_path.open('w') as log:
            process=subprocess.Popen([binary,'--config',str(root/'configs/robots/g1/reference.yaml'),
                '--retarget-config',str(root/'configs/robots/g1/retarget/umr.json'),'--target','simulator',
                '--body-only','--no-viewer','--no-voice-prompts','--actual-human-height','1.8',
                '--min-link-height-align-strategy','none'],stdout=log,stderr=subprocess.STDOUT,
                env={**os.environ,'ROBOT_RETARGET_UMR_ASSETS':str(assets)})
            def pump(seconds,poses):
                nonlocal sequence
                start=time.monotonic()
                while time.monotonic()-start<seconds:
                    sequence+=1;now=time.time_ns();mono=time.monotonic_ns()
                    raw=PicoBody();raw.stream_id=stream;raw.sequence=sequence
                    raw.sample_timestamp_ns=raw.body_timestamp_ns=mono;raw.joint_names=names
                    raw.header.frame_id='pico_sdk_unity';raw.header.stamp.sec=now//10**9;raw.header.stamp.nanosec=now%10**9
                    values=poses(min(1.,(time.monotonic()-start)/seconds)) if callable(poses) else poses
                    raw.joint_poses=values.flatten().tolist();publisher.publish(raw)
                    rclpy.spin_once(node,timeout_sec=.003);time.sleep(.008)
                    assert process.poll() is None,log_path.read_text()
            def blend(u):
                poses=standing*(1-u)+crouching*u
                poses[:,3:]=[rotation([u]).as_quat()[0] for rotation in rotations]
                return poses
            try:
                for _ in range(100):
                    pump(.1,invalid)
                    if any('Invalid PICO leg-length calibration' in s['retarget_error'] for s in statuses):break
                assert any('Invalid PICO leg-length calibration' in s['retarget_error'] for s in statuses),(statuses[-3:],log_path.read_text())
                pump(2.,standing)
                assert references and not statuses[-1]['retarget_error'] and not statuses[-1]['holding'],statuses[-3:]
                height=references[-1].root_pos_w[2]
                pump(2.,blend);start=len(references);pump(1.,crouching)
                assert not statuses[-1]['holding'] and not statuses[-1]['candidate_error'],statuses[-3:]
                assert min(m.joint_pos[6] for m in references[start:]) < -1.59
                assert references[-1].root_pos_w[2]<height-.4
                pump(2.,lambda u:blend(1-u));pump(1.,standing)
                assert not statuses[-1]['holding'] and not statuses[-1]['retarget_error'],statuses[-3:]
                assert abs(references[-1].root_pos_w[2]-height)<.03
                print('Failed input recovered; deep squat crossed old IK range and returned to standing')
            finally:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:process.kill();process.wait()
                node.destroy_node();rclpy.shutdown()
    return 0


if __name__=='__main__':sys.exit(main(*sys.argv[1:]))

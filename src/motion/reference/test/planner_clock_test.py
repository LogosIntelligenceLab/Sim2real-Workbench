"""Replay must publish at 50 Hz without stalls or skipped frames."""
import os
os.environ.update(ROS_DOMAIN_ID='218', ROS_LOCALHOST_ONLY='0',
    CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import numpy as np
import rclpy
from robot_interfaces.msg import RobotReference
from std_msgs.msg import String
from replay_fixture import replay


def main(binary, root):
    root=Path(root)
    with tempfile.TemporaryDirectory(prefix='reference-clock-') as directory:
        base=Path(directory)
        path=replay(root,base,dx=.0002)
        rclpy.init();node=rclpy.create_node('reference_clock_test')
        references=[];states=[]
        commands=node.create_publisher(String,'/sim/reference/command',8)
        node.create_subscription(RobotReference,'/robot/reference',references.append,128)
        node.create_subscription(String,'/sim/reference/status',lambda m:states.append(json.loads(m.data)),8)
        with (base/'node.log').open('w') as log:
            process=subprocess.Popen([binary,'--initial-mode','retarget','--actual-human-height','1.8',
                '--min-link-height-align-strategy','none','--planner-config',str(path),
                '--retarget-config',str(root/'configs/robots/g1/retarget/gmr.json'),
                '--target','simulator','--body-only','--no-viewer','--no-voice-prompts'],stdout=log,stderr=subprocess.STDOUT)
            try:
                def receive():
                    rclpy.spin_once(node, timeout_sec=.02)
                    if process.poll() is not None:
                        raise AssertionError((base / 'node.log').read_text())

                # Model initialization and DDS discovery are not part of the
                # playback clock. Bound startup separately, then sample 600 ticks.
                startup_deadline = time.monotonic() + 12
                while (not states or not commands.get_subscription_count()) and time.monotonic()<startup_deadline:
                    receive()
                assert states and states[-1]['mode']=='retarget' and not references
                commands.publish(String(data=json.dumps(dict(mode='planner'))))
                while not references and time.monotonic() < startup_deadline:
                    receive()
                assert references, (base / 'node.log').read_text()
                end = time.monotonic() + 12
                while time.monotonic() < end:
                    receive()
                assert len(references) > 550, len(references)
                q=np.asarray([m.joint_pos for m in references])
                xyz=np.asarray([m.root_pos_w for m in references])
                assert np.isfinite(q).all() and np.max(np.abs(q))<3.2,np.max(np.abs(q))
                assert np.max(np.linalg.norm(xyz[:,:2],axis=1))<.25,(xyz[0],xyz[-1],states[-1])
                assert .5<float(xyz[:,2].min()) and float(xyz[:,2].max())<1.1
                assert xyz[-1,0]>.1,xyz[-1]
                assert np.min(np.diff(xyz[:,0]))>=0.
                stable=[s for s in states if s['sequence']>100]
                assert stable and all(s['mode']=='planner' and s['stream_id']==states[0]['stream_id'] for s in stable)
                assert np.mean([s['holding'] for s in stable])<.1,stable[-3:]
                assert not any(s.get('candidate_error') or s['planner_error'] for s in stable),stable[-3:]
                assert len({m.stream_id for m in references})==1
                print(f'{len(references)} fixed-rate references: continuous motion on the replay timeline')
            finally:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.kill();process.wait()
                node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main(*sys.argv[1:])

"""Unused Planner assets cannot block Retarget; all sources use physical G1 bounds."""
import os
os.environ.update(ROS_DOMAIN_ID='222',ROS_LOCALHOST_ONLY='0',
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
from robot_interfaces.msg import PicoBody,RobotReference
from std_msgs.msg import String
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'retarget/test'))
from human_fixture import body
from pico_fixture import to_pico_poses


def main(binary,directory):
    root=Path(directory).resolve();binary=str(Path(binary).resolve())
    with tempfile.TemporaryDirectory(prefix='source-validation-') as tmp:
        base=Path(tmp)
        config=json.loads((root/'configs/robots/g1/retarget/gmr.json').read_text())
        common=[binary,'--target','simulator','--body-only','--no-viewer','--no-voice-prompts',
            '--retarget-config',str(root/'configs/robots/g1/retarget/gmr.json'),
            '--actual-human-height','1.8','--min-link-height-align-strategy','none']
        missing=base/'missing.yaml'
        for mode,success in [('retarget',True),('planner',False)]:
            checked=subprocess.run([*common,'--initial-mode',mode,'--planner-config',str(missing),'--check'],capture_output=True,text=True)
            assert (checked.returncode==0)==success,(mode,checked.stdout,checked.stderr)
        rclpy.init();node=rclpy.create_node('reference_source_validation')
        references=[];statuses=[]
        node.create_subscription(RobotReference,'/robot/reference',references.append,128)
        node.create_subscription(String,'/sim/reference/status',lambda m:statuses.append(json.loads(m.data)),32)
        publisher=node.create_publisher(PicoBody,'/pico/body_raw',8)
        commands=node.create_publisher(String,'/sim/reference/command',8)
        sequence=0;stream=str(uuid.uuid4())
        poses = to_pico_poses(np.asarray(body(0))).flatten().tolist()
        def pump(seconds,process,human=False):
            nonlocal sequence
            until=time.monotonic()+seconds
            while time.monotonic()<until:
                if human:
                    sequence+=1;now=time.time_ns();mono=time.monotonic_ns()
                    raw=PicoBody();raw.stream_id=stream;raw.sequence=sequence
                    raw.sample_timestamp_ns=raw.body_timestamp_ns=mono;raw.joint_names=config['body_joint_names']
                    raw.header.frame_id='pico_sdk_unity';raw.header.stamp.sec=now//10**9;raw.header.stamp.nanosec=now%10**9
                    raw.joint_poses=poses;publisher.publish(raw)
                rclpy.spin_once(node,timeout_sec=.005)
                assert process.poll() is None,log_path.read_text()
        def stop(process):
            process.send_signal(signal.SIGINT);process.wait(timeout=8)
            until=time.monotonic()+.5
            while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.02)
        try:
            # An optional backend with missing weights must never be advertised.
            pc=yaml.safe_load((root/'src/motion/planner/examples/g1/replay.yaml').read_text())
            pc.update(artifact=str(base/'missing-trajectory.txt'), planner_only=False, allow_hybrid=True)
            planner_path=base/'planner.yaml';planner_path.write_text(yaml.safe_dump(pc))
            for args in (['--initial-mode','planner'], ['--preload-planner']):
                check=subprocess.run([*common,'--planner-config',str(planner_path),'--check',*args],
                                     capture_output=True,text=True)
                assert check.returncode!=0,check.stdout
            log_path=base/'retarget.log'
            with log_path.open('w') as log:
                process=subprocess.Popen([*common,'--planner-config',str(planner_path)],stdout=log,stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline and (not references or not statuses or statuses[-1]['holding']):
                        pump(.1, process, True)
                    assert references and statuses and not statuses[-1]['holding'],(statuses[-3:],log_path.read_text())
                    assert statuses[-1]['planner_error'] and not statuses[-1]['keyboard_velocity']
                    assert not {'planner','retarget+planner'}.intersection(statuses[-1]['supported_modes'])
                    epoch=statuses[-1]['epoch']
                    for mode in ('planner','retarget+planner'):
                        start=len(references)
                        commands.publish(String(data=json.dumps({'mode':mode})))
                        pump(1.,process,True)
                        assert len(references)>start+30 and statuses[-1]['error'],statuses[-3:]
                        assert statuses[-1]['mode']==statuses[-1]['requested_mode']=='retarget'
                        assert statuses[-1]['epoch']==epoch and not statuses[-1]['holding']
                    commands.publish(String(data='{"mode":"retarget"}'));pump(.8,process,True)
                    assert statuses[-1]['requested_mode']=='retarget' and not statuses[-1]['holding'],statuses[-3:]
                finally:stop(process)
            # A replay FIFO with no writer blocks the plugin in open(). Neither
            # mandatory checks nor the optional worker's destructor may hang.
            fifo = base / "blocked.motion"
            os.mkfifo(fifo)
            pc.update(artifact=str(fifo))
            planner_path.write_text(yaml.safe_dump(pc))
            profile = yaml.safe_load((root / "configs/robots/g1/reference.yaml").read_text())
            profile["planner_startup_timeout_s"] = .2
            config_path = base / "timeout.yaml"
            config_path.write_text(yaml.safe_dump(profile))
            blocked = [*common, "--planner-config", str(planner_path), "--config", str(config_path)]
            for args in (["--preload-planner", "--check"], ["--initial-mode", "planner"]):
                check = subprocess.run([*blocked, *args], capture_output=True, text=True, timeout=6)
                assert check.returncode != 0 and "timed out" in check.stderr, check
            references.clear()
            statuses.clear()
            log_path = base / "timeout.log"
            with log_path.open("w") as log:
                process = subprocess.Popen(blocked, stdout=log, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 7
                    while time.monotonic() < deadline and (len(references) < 20 or not statuses):
                        pump(.1, process, True)
                    assert len(references) >= 20 and statuses, log_path.read_text()
                    status = statuses[-1]
                    assert "timed out" in status["planner_error"], status
                    assert status["mode"] == "retarget" and not status["holding"], status
                    assert not {"planner", "retarget+planner"}.intersection(status["supported_modes"])
                finally:
                    stop(process)
            # A physically valid hip angle must not be rejected by IK's search bounds.
            references.clear();statuses.clear();rows=[]
            for i in range(400):
                q=config['default_joint_pos'].copy();q[0]=-1.8 if 30<=i<100 else -3. if 100<=i<140 else -.2
                q[11]=-.5 if 100<=i<140 else .5 if 140<=i<180 else 0.
                rows.append(' '.join(map(str,q+[i*.001,0.,.8,1.,0.,0.,0.])))
            motion=base/'physical.motion';motion.write_text('g1_reference_replay_v1 50 400\n'+' '.join(config['reference_joint_names'])+'\n'+'\n'.join(rows)+'\n')
            pc.update(backend='g1_reference_replay_v1',artifact=str(motion),command_source='fixed',command=[0.,0.,0.])
            planner_path.write_text(yaml.safe_dump(pc));log_path=base/'planner.log'
            with log_path.open('w') as log:
                process=subprocess.Popen([*common,'--initial-mode','planner','--planner-config',str(planner_path)],stdout=log,stderr=subprocess.STDOUT)
                try:
                    deadline=time.monotonic()+10
                    while not references and time.monotonic()<deadline:pump(.1,process)
                    assert references,log_path.read_text()
                    pump(6.,process)
                    assert any(m.joint_pos[0]<-1.7 for m in references),statuses[-3:]
                    assert all(m.joint_pos[0]>=-2.5407 for m in references)
                    # Out-of-range Planner frames keep advancing, with both ankle bounds clipped.
                    assert any(abs(m.joint_pos[11]+.2618)<1e-6 for m in references)
                    assert any(abs(m.joint_pos[11]-.2618)<1e-6 for m in references)
                    assert all(abs(m.joint_pos[11])<=.261801 for m in references)
                    assert any(abs(m.joint_pos[0]+2.5307)<1e-6 for m in references)
                    assert references[-1].root_pos_w[0]>.2,(references[-1].root_pos_w,len(references),statuses[-1])
                    stable=[s for s in statuses if s['sequence']>20]
                    assert stable and not any(s['candidate_error'] or s['holding'] for s in stable),stable[-3:]
                    assert not statuses[-1]['holding'] and not statuses[-1]['candidate_error'],statuses[-3:]
                finally:stop(process)
        finally:node.destroy_node();rclpy.shutdown()
    print('Retarget runs without Planner assets; failed loading preserves human output; physical bounds enforced')


if __name__=='__main__':main(*sys.argv[1:])

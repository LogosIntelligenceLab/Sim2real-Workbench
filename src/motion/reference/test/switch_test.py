"""Single publisher, real IK/replay handovers, Python latency and MCAP readback; no RobotIO."""
import os
os.environ.update(ROS_DOMAIN_ID='216', ROS_LOCALHOST_ONLY='0',
    CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import json
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid

import numpy as np
import rclpy
from robot_interfaces.msg import PicoBody, RobotReference, VrInput
from std_msgs.msg import String
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'retarget/test'))
from human_fixture import body
from replay_fixture import replay, standing


def main(binary, root):
    root=Path(root)
    with tempfile.TemporaryDirectory(prefix='reference-switch-') as directory:
        base=Path(directory)
        with socket.socket() as probe:
            probe.bind(('127.0.0.1',0));port=probe.getsockname()[1]
        endpoint=f'tcp://127.0.0.1:{port}'
        import yaml
        config=yaml.safe_load((root/'configs/robots/g1/reference.yaml').read_text())
        config['retarget_config']=str(root/'configs/robots/g1/retarget/gmr.json')
        config['planner_config']=str(replay(root,base,dx=.001))
        config['python'].update(endpoint=endpoint,timeout_s=.8)
        config_path=base/'reference.yaml';config_path.write_text(yaml.safe_dump(config))
        # Keep the VLA button check on loopback without a production model server.
        vla_socket=socket.socket();vla_socket.bind(('127.0.0.1',0))
        vla_config=yaml.safe_load((root/'configs/robots/g1/inference/simulator.yaml').read_text())
        vla_config.update(allowed_targets=['simulator'],host='127.0.0.1',port=vla_socket.getsockname()[1])
        vla_path=base/'vla.yaml';vla_path.write_text(yaml.safe_dump(vla_config))
        (base/'fake_reference_model.py').write_text('''
import time
import numpy as np
from robot_reference.protocol import JOINT_NAMES
class Backend:
    def __init__(self,config): pass
    def contract(self):
        return dict(history_frames=8,fps=50.,joint_names=list(JOINT_NAMES),representation='xyz_wxyz_q29')
    def infer(self,request,observations):
        time.sleep(.12)
        poses=np.repeat(request['history'][-1:],50,axis=0)
        poses[:,0]+=np.arange(1,51)*.001
        if request['instruction']=='invalid': poses[:,7]=100.
        if request['instruction']=='wide': poses[:,7]=-1.8
        return poses
''')
        worker_config=base/'worker.yaml';worker_config.write_text(yaml.safe_dump(dict(endpoint=endpoint,backend='fake_reference_model:Backend')))
        env={**os.environ,'PYTHONPATH':str(base)+os.pathsep+os.environ.get('PYTHONPATH','')}
        worker=subprocess.Popen([sys.executable,'-m','robot_reference.worker','--config',str(worker_config)],env=env,stdout=subprocess.DEVNULL)
        rclpy.init();node=rclpy.create_node('reference_switch_test')
        references=[];statuses=[]
        node.create_subscription(RobotReference,'/robot/reference',references.append,128)
        node.create_subscription(String,'/sim/reference/status',lambda m:statuses.append(json.loads(m.data)),8)
        raw_pub=node.create_publisher(PicoBody,'/pico/body_raw',8)
        vr_pub=node.create_publisher(VrInput,'/pico/controllers',8)
        commands=node.create_publisher(String,'/sim/reference/command',8)
        source=str(uuid.uuid4());sequence=0;body_offset=0.;raw_enabled=True
        retarget_config=json.loads((root/'configs/robots/g1/retarget/gmr.json').read_text())
        names=retarget_config['body_joint_names']
        # Build a consistent upright human fixture by inverting the calibrated IK targets
        # at the model's standing pose. Identity rotations on every PICO joint are not
        # an upright calibrated skeleton and would test an out-of-distribution takeover.
        import mujoco
        from scipy.spatial.transform import Rotation
        model=mujoco.MjModel.from_xml_path(str(root/'src/core/description/models/g1/body/g1_mocap_29dof.xml'))
        data=mujoco.MjData(model)
        _,seed=standing(root)
        data.qpos[:3]=[0.,0.,seed[31]];data.qpos[3:7]=[1.,0.,0.,0.]
        for name,value in zip(retarget_config['reference_joint_names'],seed[:29]):
            joint=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)
            data.qpos[model.jnt_qposadr[joint]]=value
        mujoco.mj_forward(model,data)
        aligned=np.asarray(body(0),dtype=float)
        scales=retarget_config['ik']['human_scale_table']
        human_root=np.asarray(data.qpos[:3])/scales['Pelvis']
        for robot_name, row in retarget_config['ik']['ik_match_table1'].items():
            human_name,_,_,offset,qoffset=row
            index=names.index(human_name)
            robot=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,robot_name)
            rotation=Rotation.from_quat(data.xquat[robot][[1,2,3,0]])
            source_rotation=rotation*Rotation.from_quat(np.asarray(qoffset)[[1,2,3,0]]).inv()
            aligned[index,:3]=human_root+(data.xpos[robot]-data.qpos[:3]-rotation.apply(offset))/scales[human_name]
            aligned[index,3:]=source_rotation.as_quat()
        unity=aligned.copy();unity[:,:3]=aligned[:,[0,2,1]]*np.array([1.,1.,-1.])
        unity[:,3:]=(Rotation.from_euler('x',-90,degrees=True)*Rotation.from_quat(aligned[:,3:])).as_quat()
        log=open(base/'node.log','w+')
        process=subprocess.Popen([binary,'--config',str(config_path),'--vla-config',str(vla_path),'--no-viewer','--no-voice-prompts',
                                  '--actual-human-height','1.8','--min-link-height-align-strategy','none'],stdout=log,stderr=subprocess.STDOUT)
        def pump(seconds,buttons=(),moving=False,right_grip=0.,left_grip=0.):
            nonlocal sequence
            until=time.monotonic()+seconds
            while time.monotonic()<until:
                now=time.time_ns();mono=time.monotonic_ns();sequence+=1
                raw=PicoBody();raw.stream_id=source;raw.sequence=sequence
                raw.sample_timestamp_ns=raw.body_timestamp_ns=mono
                raw.header.frame_id='pico_sdk_unity';raw.header.stamp.sec=now//10**9;raw.header.stamp.nanosec=now%10**9
                raw.joint_names=names
                values=unity.copy()
                values[:,0]+=body_offset
                raw.joint_poses=values.flatten().tolist()
                if raw_enabled:raw_pub.publish(raw)
                vr=VrInput();vr.stream_id=source;vr.sequence=sequence;vr.sample_timestamp_ns=vr.read_timestamp_ns=mono
                vr.header.stamp=raw.header.stamp;vr.left_valid=vr.right_valid=True;vr.left_axis=[0.,.2 if moving else 0.]
                vr.right_grip=right_grip;vr.left_grip=left_grip
                for button in buttons:setattr(vr,button,True)
                vr_pub.publish(vr)
                rclpy.spin_once(node,timeout_sec=.005);time.sleep(.008)
                if process.poll() is not None:
                    log.flush();raise AssertionError('Reference exited: '+(base/'node.log').read_text())
        def wait_mode(mode):
            for _ in range(50):
                pump(.1)
                if statuses and statuses[-1]['mode']==mode:return
            raise AssertionError((mode,statuses[-3:],(base/'node.log').read_text()))
        def command(mode):commands.publish(String(data=json.dumps(dict(mode=mode))))
        try:
            deadline=time.monotonic()+10
            while not references and time.monotonic()<deadline:pump(.1)
            assert references,(base/'node.log').read_text()
            pump(3)
            assert len(references)>40,(len(references),(base/'node.log').read_text())
            assert statuses[-1]['mode']=='retarget',statuses[-1]
            assert 'planner' in statuses[0]['supported_modes'] and not statuses[0]['planner_error']
            # Removing the fixture after startup proves that switching reuses the resident model.
            (base/'test.motion').unlink()
            # Removed chord, missing/late/released modifiers and multi-button input are inert.
            pump(.12,('left_axis_click','right_axis_click'));pump(.15)
            pump(.12,('y',));pump(.15)
            pump(.08,('y',));pump(.08,('y',),right_grip=1.);pump(.15,right_grip=1.)
            pump(.12,('y',),right_grip=1.);pump(.15)
            pump(.12,('a',),right_grip=1.,left_grip=1.);pump(.15,right_grip=1.,left_grip=1.)
            pump(.12,('y','a'),right_grip=1.);pump(.15,right_grip=1.)
            assert statuses[-1]['requested_mode']=='retarget' and not statuses[-1]['paused'],statuses[-1]
            # A reconnect while a button is held must not become a new shortcut.
            time.sleep(.35)
            pump(.12,('y',),right_grip=1.);pump(.15,right_grip=1.)
            assert statuses[-1]['requested_mode']=='retarget',statuses[-1]
            first_switch_index=len(references)-1
            # Actual PICO press/release path; holding does not switch until release.
            pump(.15,('y',),right_grip=1.)
            assert statuses[-1]['requested_mode']=='retarget',statuses[-1]
            pump(.15,right_grip=1.)
            wait_mode('planner');pump(3,moving=True)
            body_offset=1.5
            pump(.12,('x',),right_grip=1.);pump(.15,right_grip=1.)
            wait_mode('retarget');pump(.7)
            # Pause stops all output motion, while reference time continues.
            pump(.12,('left_axis_click',));pump(.25)
            assert statuses[-1]['paused'],statuses[-1]
            held=references[-1];start=len(references);pump(.35)
            assert all(np.array_equal(m.joint_pos,held.joint_pos) and np.array_equal(m.root_pos_w,held.root_pos_w) for m in references[start:])
            pump(.12,('right_axis_click',));pump(.25)
            assert not statuses[-1]['paused'],statuses[-1]
            command('python');wait_mode('python');pump(.5)
            commands.publish(String(data=json.dumps(dict(mode='python',instruction='wide'))))
            pump(1.5)
            assert references[-1].joint_pos[0]<-1.7 and not statuses[-1]['candidate_error'],statuses[-3:]
            # A late Python reply cannot switch the requested mode back.
            command('retarget');wait_mode('retarget');pump(.8)
            assert statuses[-1]['requested_mode']=='retarget'
            status_start=len(statuses)
            commands.publish(String(data=json.dumps(dict(mode='python',instruction='invalid'))))
            pump(1)
            assert statuses[-1]['mode']=='retarget' and statuses[-1]['requested_mode']=='python'
            assert any(s.get('candidate_error') for s in statuses[status_start:]),statuses[-3:]
            assert not statuses[-1]['holding'],statuses[-1]
            commands.publish(String(data=json.dumps(dict(mode='retarget',instruction=''))))
            pump(.3)
            assert node.count_publishers('/robot/reference')==1
            assert len({m.stream_id for m in references})==1
            assert all(b.sequence>a.sequence and b.sample_timestamp_ns>a.sample_timestamp_ns for a,b in zip(references,references[1:]))
            roots=np.array([m.root_pos_w for m in references]);joints=np.array([m.joint_pos for m in references])
            assert np.isfinite(roots).all() and np.isfinite(joints).all()
            assert np.max(np.linalg.norm(np.diff(roots,axis=0),axis=1))<.15,np.max(np.linalg.norm(np.diff(roots,axis=0),axis=1))
            jump=np.max(np.abs(np.diff(joints,axis=0)),axis=1);worst=first_switch_index+int(np.argmax(jump[first_switch_index:]))
            assert jump[worst]<.5,(float(jump[worst]),worst,[(s['sequence'],s['mode'],s['epoch'],s['paused']) for s in statuses if abs(s['sequence']-worst)<20])
            assert not statuses[-1]['retarget_error'] and not statuses[-1]['planner_error'],statuses[-1]
            # Verify serialization and readback of the new status alongside the existing reference type.
            from mcap.writer import Writer
            from mcap.reader import make_reader
            from rclpy.serialization import serialize_message, deserialize_message
            bag=base/'switch.mcap'
            with bag.open('wb') as output:
                writer=Writer(output);writer.start(profile='ros2')
                ref_schema=writer.register_schema('robot_interfaces/msg/RobotReference','ros2msg',
                    (root/'src/core/interfaces/msg/RobotReference.msg').read_bytes())
                status_schema=writer.register_schema('std_msgs/msg/String','ros2msg',b'string data\n')
                ref_channel=writer.register_channel('/robot/reference','cdr',ref_schema)
                status_channel=writer.register_channel('/sim/reference/status','cdr',status_schema)
                for message in references:
                    writer.add_message(ref_channel,message.sample_timestamp_ns,serialize_message(message),message.sample_timestamp_ns,message.sequence)
                for index, state in enumerate(statuses):
                    writer.add_message(status_channel,index,serialize_message(String(data=json.dumps(state))),index,index)
                writer.finish()
            read_refs=[];read_modes=[]
            with bag.open('rb') as source_file:
                for schema, channel, message in make_reader(source_file).iter_messages():
                    if channel.topic=='/robot/reference':read_refs.append(deserialize_message(message.data,RobotReference))
                    else:read_modes.append(json.loads(deserialize_message(message.data,String).data)['mode'])
            assert len(read_refs)==len(references) and {'retarget','planner','python'}<=set(read_modes)
            assert read_refs[-1].stream_id==references[-1].stream_id
            # This replay fixture does not opt into Hybrid. Reject B without changing mode.
            pump(.12,('b',),right_grip=1.);pump(.15,right_grip=1.)
            assert statuses[-1]['mode']==statuses[-1]['requested_mode']=='retarget',statuses[-1]
            assert 'retarget+planner' not in statuses[-1]['supported_modes'],statuses[-1]
            pump(.12,('x',),right_grip=1.);pump(.15,right_grip=1.);wait_mode('retarget')
            # A requests VLA even when its model server is unavailable; no false applied mode.
            pump(.12,('a',),right_grip=1.);pump(.3,right_grip=1.)
            assert statuses[-1]['requested_mode']=='vla' and statuses[-1]['mode']=='retarget',statuses[-1]
            pump(.12,('x',),right_grip=1.);pump(.2,right_grip=1.)
            assert statuses[-1]['requested_mode']=='retarget',statuses[-1]
            print(f'{len(references)} references; mode shortcuts, incompatible hybrid rejection, modifier/reconnect guards, pause, Python latency, continuous stream passed')
        finally:
            for child in (process,worker):
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:child.wait(timeout=8)
                    except subprocess.TimeoutExpired:child.kill();child.wait()
            node.destroy_node();rclpy.shutdown();log.close();vla_socket.close()

if __name__=='__main__':main(*sys.argv[1:])

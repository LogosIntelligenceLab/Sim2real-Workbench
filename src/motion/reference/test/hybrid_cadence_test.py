"""Hybrid reference fusion must preserve Planner cadence and world-space leg frames."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

os.environ.update(ROS_DOMAIN_ID='226', ROS_LOCALHOST_ONLY='0',
    CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>')
import numpy as np
import mujoco
from replay_fixture import replay
import rclpy
from robot_interfaces.msg import HumanBodyReference, PicoBody, RobotReference
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
import yaml
from pico_fixture import ROOT, to_pico_poses


def fixture(directory, backend):
    planner_path=replay(ROOT,directory,count=3000,dx=.005,hybrid=True)
    config=yaml.safe_load((ROOT/'configs/robots/g1/reference.yaml').read_text())
    profile=ROOT/f'configs/robots/g1/retarget/{backend}.json'
    config.update(retarget_config=str(profile),planner_config=str(planner_path))
    path=directory/'reference.yaml';path.write_text(yaml.safe_dump(config));return path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary',type=Path)
    parser.add_argument('--backend',choices=['gmr','umr'],default='gmr')
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args();args.out=args.out.resolve();args.out.mkdir(parents=True,exist_ok=True)
    (args.out/'result.json').write_text(json.dumps({'passed':False}))
    config=fixture(args.out,args.backend)
    clip=json.loads((ROOT/'src/motion/reference/examples/g1/human_standing.json').read_text())
    names=clip['joint_names']
    source=np.array(clip['frames'][0])
    upper=[i for i,name in enumerate(names) if not name.endswith(('_Hip','_Knee','_Ankle','_Foot'))]
    tilt=Rotation.from_euler('y',.4)
    source[upper,:3]=tilt.apply(source[upper,:3]-source[0,:3])+source[0,:3]
    source[upper,3:]=(tilt*Rotation.from_quat(source[upper,3:])).as_quat()
    source=to_pico_poses(source)
    model=mujoco.MjModel.from_xml_path(str(ROOT/'src/core/description/models/g1/simulation/empty.xml'));data=mujoco.MjData(model)
    joint_names=json.loads((ROOT/f'configs/robots/g1/retarget/{args.backend}.json').read_text())['reference_joint_names']
    addresses=[model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in joint_names]
    legs=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,side+'_'+part+'_link') for side in ['left','right'] for part in ['hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll']]
    def leg_fk(poses):
        frames=[]
        for q in poses:
            data.qpos[:7]=q[:7];data.qpos[addresses]=q[7:];mujoco.mj_forward(model,data)
            frames.append(np.r_[data.xpos[legs].ravel(),data.xmat[legs].ravel()])
        return np.array(frames)
    rclpy.init();node=rclpy.create_node('hybrid_cadence_test');refs=[];statuses=[]
    humans=[]
    node.create_subscription(HumanBodyReference,'/robot/body',humans.append,8)
    node.create_subscription(RobotReference,'/robot/reference',refs.append,256)
    node.create_subscription(String,'/sim/reference/status',lambda m:statuses.append(json.loads(m.data)),64)
    publisher=node.create_publisher(PicoBody,'/pico/body_raw',8);sequence=0;stream=str(uuid.uuid4())
    commands=node.create_publisher(String,'/sim/reference/command',8)
    def pump(seconds,send_body=True):
        nonlocal sequence
        end=time.monotonic()+seconds;last_body=0
        while time.monotonic()<end:
            now=time.monotonic_ns()
            if send_body and now-last_body>=10000000:
                sequence+=1;last_body=now;message=PicoBody();message.header.frame_id='pico_sdk_unity'
                message.header.stamp.sec,message.header.stamp.nanosec=divmod(time.time_ns(),10**9)
                message.stream_id=stream;message.sequence=sequence;message.sample_timestamp_ns=message.body_timestamp_ns=now
                message.joint_names=names;message.joint_poses=source.ravel().tolist();publisher.publish(message)
            rclpy.spin_once(node,timeout_sec=.001)
    runs={}
    try:
        for mode in ['planner','retarget+planner']:
            refs.clear();statuses.clear();humans.clear()
            with (args.out/(mode+'.log')).open('w') as log:
                process=subprocess.Popen([str(args.binary.resolve()),'--config',str(config),'--initial-mode',mode,
                    '--target','simulator','--body-only','--no-viewer','--no-voice-prompts',
                    '--min-link-height-align-strategy','none'],stdout=log,stderr=log)
                try:
                    deadline=time.monotonic()+20
                    while not refs and time.monotonic()<deadline:
                        pump(.1);assert process.poll() is None,(args.out/(mode+'.log')).read_text()
                    assert refs,'No reference output'
                    pump(1);start=len(refs);pump(5)
                    assert process.poll() is None
                    poses=np.array([[*m.root_pos_w,*m.root_quat_wxyz,*m.joint_pos] for m in refs])
                    base=leg_fk(poses)
                    # Each fixture Planner step advances all legs by 5 mm.
                    # Hip bending alone cannot create a new locomotion frame.
                    unique=base[np.r_[True,np.max(abs(np.diff(base,axis=0)),axis=1)>1e-4]]
                    active=base[start:];updates=int(np.count_nonzero(np.max(abs(np.diff(active,axis=0)),axis=1)>1e-4))
                    ratio=updates/max(1,len(active)-1);assert ratio>.9,(mode,ratio,statuses[-3:])
                    runs[mode]=dict(base=unique,update_ratio=ratio,samples=len(active),updates=updates,
                        max_hip_bend_rad=max((abs(s.get('hybrid_ik',{}).get('hip_pitch_offset_rad',0)) for s in statuses),default=0))
                    np.save(args.out/(mode+'-base.npy'),base)
                    np.save(args.out/(mode+'-poses.npy'),poses)
                    (args.out/(mode+'-statuses.json')).write_text(json.dumps(statuses))
                    if mode=='retarget+planner':
                        assert humans
                        metadata=json.loads(humans[-1].configuration_json)
                        assert statuses[-1]['hybrid_ik']['method']=='robot_reference'
                        assert metadata.get('backend','gmr') in (['ik','gmr'] if args.backend=='gmr' else [args.backend])
                        if args.backend!='gmr':
                            assert metadata['height_mode']=='none'
                            assert not {'actual_human_height','body_height_calibration','source_height_m'}.intersection(metadata)
                        assert len({s['epoch'] for s in statuses})==1,('Unexpected input reset with continuous human input',statuses)
                        bend_before=statuses[-1]['hybrid_ik']['hip_pitch_offset_rad']
                        commands.publish(String(data=json.dumps({'paused':True})));pump(.5)
                        assert statuses[-1]['paused'],statuses[-1]
                        assert abs(statuses[-1]['hybrid_ik']['hip_pitch_offset_rad']-bend_before)<.04,statuses[-1]
                        resume_start=len(refs)-1
                        commands.publish(String(data=json.dumps({'paused':False})));pump(1.5)
                        assert not statuses[-1]['paused'] and not statuses[-1]['holding'],statuses[-1]
                        resume_poses=np.array([[*m.root_pos_w,*m.root_quat_wxyz,*m.joint_pos] for m in refs[resume_start:]])
                        resumed=leg_fk(resume_poses)
                        rotations=Rotation.from_quat(resume_poses[:,[4,5,6,3]])
                        root_angle_step=float(np.max((rotations[1:]*rotations[:-1].inv()).magnitude()))
                        assert root_angle_step<.04,('Pause/resume applied hip bend twice',root_angle_step)
                        runs[mode]['pause_resume_max_root_angle_step_rad']=root_angle_step
                        resume_jump=float(np.max(abs(np.diff(resumed,axis=0))))
                        assert resume_jump<.02,('Pause/resume absorbed hip bend into Planner history',resume_jump)
                        runs[mode]['pause_resume_max_leg_frame_step']=resume_jump
                        switched=[]
                        # Exercise every directed edge. Locomotion must advance
                        # throughout both upper-only transitions, including blend frames.
                        for target in ['planner','retarget+planner','retarget','planner','retarget','retarget+planner']:
                            prior=statuses[-1]
                            first=len(refs)
                            commands.publish(String(data=json.dumps({'mode':target})));deadline=time.monotonic()+12
                            while time.monotonic()<deadline:
                                pump(.1);assert process.poll() is None
                                if statuses and statuses[-1]['mode']==target and not statuses[-1]['holding'] and not statuses[-1]['transitioning']:break
                            else:raise AssertionError((target,statuses[-3:]))
                            old,new=prior['planner'],statuses[-1]['planner']
                            if 'retarget' in (prior['mode'], target):
                                assert old['generation']!=new['generation']
                                if target=='retarget':
                                    assert new['nominal_sequence']==0
                            else:
                                assert old['generation']==new['generation']
                                assert new['nominal_sequence']-old['nominal_sequence']==statuses[-1]['sequence']-prior['sequence']
                                segment=np.array([[*m.root_pos_w,*m.root_quat_wxyz,*m.joint_pos] for m in refs[first-1:]])
                                # In this fixture each leg link advances exactly 5 mm on every tick.
                                delta=np.diff(leg_fk(segment)[:,:len(legs)*3],axis=0).reshape(-1,len(legs),3)
                                np.testing.assert_allclose(np.linalg.norm(delta,axis=-1),.005,atol=2e-6)
                            switched.append(target)
                        runs[mode]['switched_modes']=switched
                        # Brief body loss holds only the upper body. Continued loss
                        # invalidates pending retarget and planner results exactly once.
                        epoch=statuses[-1]['epoch']
                        before=statuses[-1]['hybrid_upper_hold_ticks']
                        gap_start=len(refs)
                        pump(.085,False);pump(.45)
                        (args.out/'switch-statuses.json').write_text(json.dumps(statuses))
                        assert statuses[-1]['epoch']==epoch and statuses[-1]['hybrid_upper_hold_ticks']>before, (before, statuses[-3:])
                        assert len(refs)>gap_start+20, 'Lost Planner output during brief input gap'
                        pump(.7,False)
                        assert statuses[-1]['holding'] and statuses[-1]['epoch']==epoch+1,statuses[-2:]
                        assert all(np.allclose(m.joint_pos,refs[-1].joint_pos) for m in refs[-5:])
                        pump(1.)
                        assert not statuses[-1]['holding'] and statuses[-1]['epoch']==epoch+1,statuses[-2:]
                        # Change the upper-body source before the 0.5 s entry
                        # blend finishes. Compare leg links after hip compensation.
                        rapid=[]
                        for entry,destination in [('planner','retarget+planner'),('retarget+planner','planner')]:
                            commands.publish(String(data=json.dumps({'mode':'retarget'})))
                            pump(.9)
                            assert statuses[-1]['mode']=='retarget' and not statuses[-1]['transitioning']
                            first=len(refs)-1
                            commands.publish(String(data=json.dumps({'mode':entry})))
                            deadline=time.monotonic()+3
                            while statuses[-1]['mode']!=entry and time.monotonic()<deadline:
                                pump(.02)
                            pump(.08)
                            prior=statuses[-1]
                            assert prior['mode']==entry and prior['transitioning'],prior
                            commands.publish(String(data=json.dumps({'mode':destination})))
                            pump(.9)
                            final=statuses[-1]
                            assert final['mode']==destination and not final['transitioning'] and not final['holding'],final
                            assert final['planner']['generation']==prior['planner']['generation']
                            segment=np.array([[*m.root_pos_w,*m.root_quat_wxyz,*m.joint_pos] for m in refs[first:]])
                            xyz=leg_fk(segment)[:,:len(legs)*3].reshape(-1,len(legs),3)
                            step=float(np.linalg.norm(np.diff(xyz,axis=0),axis=-1).max())
                            assert step<.035,(entry,destination,step)
                            rapid.append(dict(entry=entry,destination=destination,max_leg_step_m=step))
                        runs[mode]['rapid_switches']=rapid
                finally:
                    if process.poll() is None:process.send_signal(signal.SIGINT)
                    process.wait(timeout=10);pump(1)
        count=min(len(run['base']) for run in runs.values());assert count>200,count
        np.testing.assert_allclose(runs['planner']['base'][:count],runs['retarget+planner']['base'][:count],atol=2e-6,rtol=0)
        assert runs['retarget+planner']['max_hip_bend_rad']>.1,runs['retarget+planner']
        report={key:{k:v for k,v in run.items() if k!='base'} for key,run in runs.items()}
        report.update(passed=True,equal_leg_fk_frames=count,max_leg_fk_error=float(np.max(abs(runs['planner']['base'][:count]-runs['retarget+planner']['base'][:count]))),test_model='deterministic replay fixture')
        (args.out/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()

"""Hip/waist bending must preserve every Planner leg frame in world space."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import numpy as np
from scipy.spatial.transform import Rotation
from replay_fixture import standing

ROOT=Path(__file__).resolve().parents[4]


def human_fixture(probe,bow=0.,arm=0.):
    """Generate SMPL-H poses through the independently tested native FK probe."""
    angles=np.zeros((52,3));angles[0]=[np.pi/2,0,0]
    angles[16]=[.1,-.2,-1.0+arm];angles[17]=[-.1,.2,1.0]
    rotations=Rotation.from_rotvec(angles)
    quats=rotations.as_quat();quats[0]=(Rotation.from_euler('x',bow)*rotations[0]).as_quat()
    rotations=Rotation.from_quat(quats)
    pose=dict(action='pose',root=[0,0,.9],local_wxyz=quats[:,[3,0,1,2]].tolist())
    result=subprocess.run([str(probe),str(ROOT/'checkpoints/umr-g1-smplh/manifest.json'),
        str(ROOT/'src/core/description/models/g1/simulation/empty.xml')],input=json.dumps(pose)+'\n',text=True,capture_output=True,check=True)
    joints=np.array(json.loads(result.stdout)['joints'])[:24]
    parents=[-1,0,0,0,1,2,3,4,5,6,7,8,9,9,9,12,13,14,16,17,18,19]
    global_rotations=[]
    for i,parent in enumerate(parents):global_rotations.append(rotations[i] if parent<0 else global_rotations[parent]*rotations[i])
    basis=Rotation.from_quat([0,1,0,0])
    source_quats=np.array([(q*basis.inv()).as_quat() for q in global_rotations]+[[0,0,0,1]]*2)
    return np.column_stack((joints,source_quats))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ik_probe',type=Path)
    parser.add_argument('umr_probe',type=Path)
    parser.add_argument('--out',type=Path,required=True);args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    if not (ROOT/"checkpoints/umr-g1-smplh/manifest.json").is_file():raise SystemExit(77)
    _,row=standing(ROOT)
    seed=row[29:]+row[:29]
    os.environ.setdefault("ROBOT_RETARGET_UMR_ASSETS",str(ROOT/"checkpoints/umr-g1-smplh/manifest.json"))
    fixtures=[human_fixture(args.umr_probe,angle) for angle in (0,.9)]
    process=subprocess.Popen([str(args.ik_probe),str(ROOT/'configs/robots/g1/retarget/umr.json')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    published=seed;hip_bend=0.;outputs=[];phases=[];report=dict(passed=False)
    try:
        for index in range(240):
            phase=0 if index<60 or index>=180 else 1
            body=fixtures[phase]
            request=dict(body=body.tolist(),planner=seed,published=published,hip_bend=hip_bend,epoch=1,now=(index+1)*20000000,reset=index==0)
            process.stdin.write(json.dumps(request)+'\n');process.stdin.flush()
            result=json.loads(process.stdout.readline());assert 'error' not in result,(index,result)
            published=result['qpos'];hip_bend=result['hip_bend'];outputs.append(result);phases.append(phase)
        q=np.array([row['qpos'] for row in outputs]);np.testing.assert_allclose(q[0],seed,atol=1e-7,rtol=0)
        neutral=q[45:60].mean(0);bow=q[160:180].mean(0)
        hip_change=float(np.max(abs(bow[[7,8,9,13,14,15]]-neutral[[7,8,9,13,14,15]])))
        root_change=float((Rotation.from_quat(bow[[4,5,6,3]])*Rotation.from_quat(neutral[[4,5,6,3]]).inv()).magnitude())
        import mujoco
        model=mujoco.MjModel.from_xml_path(str(ROOT/'src/core/description/models/g1/simulation/empty.xml'));data=mujoco.MjData(model)
        names=json.loads((ROOT/'configs/robots/g1/retarget/umr.json').read_text())['reference_joint_names']
        addresses=[model.jnt_qposadr[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name)] for name in names]
        feet=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,side+'_'+part+'_link') for side in ['left','right'] for part in ['hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll']]
        torso=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,'torso_link')
        def fk(pose):
            data.qpos[:7]=pose[:7];data.qpos[addresses]=pose[7:];mujoco.mj_forward(model,data)
            return data.xpos[feet].copy(),data.xmat[feet].reshape(-1,3,3).copy(),data.xmat[torso].reshape(3,3).copy()
        target_position,target_rotation,_=fk(seed)
        position_error=rotation_error=0.
        for pose in q:
            position,rotation,_=fk(pose)
            position_error=max(position_error,float(np.max(abs(position-target_position))))
            rotation_error=max(rotation_error,float(np.max(abs((Rotation.from_matrix(target_rotation)*Rotation.from_matrix(rotation).inv()).as_rotvec()))))
        torso_change=float((Rotation.from_matrix(fk(bow)[2])*Rotation.from_matrix(fk(neutral)[2]).inv()).magnitude())
        assert torso_change>.6,('Deep bending must move the torso beyond waist-only range',torso_change)
        assert hip_change>.15,('Deep bending must use hip pitch',hip_change)
        assert position_error<=1e-12 and rotation_error<=1e-12,(position_error,rotation_error)
        root_position_error=float(np.max(abs(q[:,:3]-np.array(seed[:3]))))
        root_rotation_error=float(np.max(abs((Rotation.from_quat(q[:,[4,5,6,3]])*Rotation.from_quat(np.array(seed)[[4,5,6,3]]).inv()).as_rotvec())))
        leg_joint_error=float(np.max(abs(q[:,7:19]-np.array(seed[7:19]))))
        nonhip=[i for i in range(7,19) if i not in [7,13]]
        np.testing.assert_array_equal(q[:,nonhip],np.broadcast_to(np.array(seed)[nonhip],q[:,nonhip].shape))
        np.testing.assert_allclose(q[:,7]-seed[7],q[:,13]-seed[13],atol=1e-12,rtol=0)
        assert max(abs(row['hip_bend']) for row in outputs)<=.600001
        assert np.max(abs(np.diff([row['hip_bend'] for row in outputs])))<=.030001
        waist_change=float(np.max(abs(bow[19:22]-neutral[19:22])))
        assert waist_change>.15,('Bending must move the waist',waist_change)
        assert np.max(abs(np.diff(q[:,7:],axis=0)))<=.1201,'Configured joint velocity bound exceeded'
        assert max(row['foot_position_error'] for row in outputs)<=.0101
        assert max(row['foot_rotation_error'] for row in outputs)<=.0601
        # Re-entry starts exactly at the final published reference.
        request.update(published=published,hip_bend=hip_bend,epoch=2,now=5000000000)
        process.stdin.write(json.dumps(request)+'\n');process.stdin.flush();reset=json.loads(process.stdout.readline())
        assert 'error' not in reset,reset
        np.testing.assert_allclose(reset['qpos'],published,atol=1e-5,rtol=0)
        report.update(hip_change_rad=hip_change,pelvis_rotation_change_rad=root_change,waist_change_rad=waist_change,
            max_foot_position_error_m=max(row['foot_position_error'] for row in outputs),
            max_foot_rotation_error_rad=max(row['foot_rotation_error'] for row in outputs),
            root_position_offset_m=root_position_error,root_rotation_offset_rad=root_rotation_error,hip_pitch_offset_max_rad=leg_joint_error,
            torso_rotation_change_rad=torso_change,independent_foot_position_error_m=position_error,
            independent_foot_rotation_error_rad=rotation_error,
            solve_p99_ms=float(np.percentile([row['solve_ms'] for row in outputs],99)),
            human_prepare_p99_ms=float(np.percentile([row['human_ms'] for row in outputs],99)),
            combined_p99_ms=float(np.percentile([row['ms'] for row in outputs],99)),samples=len(outputs))
        # Repeated forward and reverse strides with reset boundaries.
        trajectory=np.tile(seed,(240,1))
        trajectory[:,0]+=.1*np.sin(np.arange(len(trajectory))*.1)
        trajectory[:,7]+=.03*np.sin(np.arange(len(trajectory))*.1)
        trajectory[:,13]-=.03*np.sin(np.arange(len(trajectory))*.1)
        walking=[];epoch=2;errors=np.zeros(5)
        for index,planned in enumerate(trajectory):
            reset=index%120==0
            if reset:epoch+=1;published=planned.tolist();hip_bend=0.
            request=dict(body=fixtures[1].tolist(),planner=planned.tolist(),published=published,
                hip_bend=hip_bend,epoch=epoch,now=10000000000+index*20000000,reset=reset)
            process.stdin.write(json.dumps(request)+'\n');process.stdin.flush()
            result=json.loads(process.stdout.readline());assert 'error' not in result,(index,result)
            if reset:np.testing.assert_allclose(result['qpos'][19:],published[19:],atol=1e-6,rtol=0)
            published=result['qpos'];hip_bend=result['hip_bend'];walking.append(result)
            actual=np.array(published)
            np.testing.assert_array_equal(actual[nonhip],planned[nonhip])
            position,rotation,_=fk(actual);target_position,target_rotation,_=fk(planned)
            difference=[np.max(abs(actual[:3]-planned[:3])),
                np.max(abs((Rotation.from_quat(planned[[4,5,6,3]]).inv()*Rotation.from_quat(actual[[4,5,6,3]])).as_rotvec())),
                np.max(abs(actual[nonhip]-planned[nonhip])),np.max(abs(position-target_position)),
                np.max(abs((Rotation.from_matrix(target_rotation)*Rotation.from_matrix(rotation).inv()).as_rotvec()))]
            errors=np.maximum(errors,difference)
        assert np.all(errors[2:]<=1e-12),errors
        assert max(abs(row['hip_bend']) for row in walking)>.1
        assert len(walking)==len(trajectory)
        report['walking']=dict(samples=len(walking),resets=epoch-2,
            root_position_error_m=float(errors[0]),root_rotation_error_rad=float(errors[1]),
            nonhip_leg_joint_error_rad=float(errors[2]),foot_position_error_m=float(errors[3]),foot_rotation_error_rad=float(errors[4]))
        (args.out/'walking.json').write_text(json.dumps(walking))
        # Close to either physical hip limit, the common bend must respect
        # the tighter hip without changing the nominal leg world transforms.
        limited=np.array(seed)
        # Use named IDs rather than assuming identical left/right limits.
        for joint,margin in [(0,.015),(6,.04)]:
            jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,names[joint])
            limited[7+joint]=model.jnt_range[jid,0]+margin
        published=limited.tolist();hip_bend=0.;bound_steps=[]
        target_position,target_rotation,_=fk(limited)
        for index in range(50):
            request=dict(body=fixtures[1].tolist(),planner=limited.tolist(),published=published,hip_bend=hip_bend,
                epoch=100,now=30000000000+index*20000000,reset=index==0)
            process.stdin.write(json.dumps(request)+'\n');process.stdin.flush()
            result=json.loads(process.stdout.readline());assert 'error' not in result,(index,result)
            published=result['qpos'];hip_bend=result['hip_bend'];bound_steps.append(hip_bend)
            assert -.600001<=hip_bend<=.015001,result
            position,rotation,_=fk(published)
            np.testing.assert_allclose(position,target_position,atol=1e-12,rtol=0)
            np.testing.assert_allclose(rotation,target_rotation,atol=1e-12,rtol=0)
            for joint in [0,6]:
                jid=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,names[joint])
                assert model.jnt_range[jid,0]-1e-9<=published[7+joint]<=model.jnt_range[jid,1]+1e-9
        assert max(bound_steps)>.014,('Hip should reach, but not exceed, the tighter bound',bound_steps)
        report['physical_hip_limit']=dict(samples=len(bound_steps),max_bend_rad=max(bound_steps),allowed_positive_bend_rad=.015)
        report['passed']=True
    finally:
        try:process.stdin.close()
        except BrokenPipeError:pass
        process.wait(timeout=10)
        np.savez(args.out/'poses.npz',qpos=[row['qpos'] for row in outputs],phases=phases)
        (args.out/'steps.json').write_text(json.dumps(outputs))
        (args.out/'result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))


if __name__=='__main__':main()

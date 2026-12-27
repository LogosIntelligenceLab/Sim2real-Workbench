"""Calibrated PICO samples shared by the isolated Reference and WBC tests."""
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]


def standing_fixture(seed):
    """Invert the existing IK calibration at the selected Planner's seed qpos."""
    import mujoco
    cfg=json.loads((ROOT/'configs/robots/g1/retarget/gmr.json').read_text());names=cfg['body_joint_names']
    model=mujoco.MjModel.from_xml_path(str(ROOT/'src/core/description/models/g1/body/g1_mocap_29dof.xml'))
    data=mujoco.MjData(model);data.qpos[:7]=seed[:7]
    for name,value in zip(cfg['reference_joint_names'],seed[7:]):
        joint=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,name);data.qpos[model.jnt_qposadr[joint]]=value
    mujoco.mj_forward(model,data)
    # Unused PICO bodies retain a valid identity rotation.
    aligned=np.zeros((len(names),7));aligned[:,6]=1
    scales=cfg['ik']['human_scale_table'];human_root=data.qpos[:3]/scales['Pelvis']
    for robot_name,row in cfg['ik']['ik_match_table1'].items():
        human_name,_,_,offset,qoffset=row;index=names.index(human_name)
        robot=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,robot_name)
        rotation = data.xquat[robot]
        inverse = np.array(qoffset) * [1, -1, -1, -1]
        source, delta = np.empty(4), np.empty(3)
        mujoco.mju_mulQuat(source, rotation, inverse / np.linalg.norm(inverse))
        mujoco.mju_rotVecQuat(delta, np.asarray(offset, dtype=float), rotation)
        aligned[index,:3] = human_root + (data.xpos[robot]-data.qpos[:3]-delta)/scales[human_name]
        aligned[index,3:] = source[[1, 2, 3, 0]]
    return names, to_pico_poses(aligned)


def to_pico_poses(aligned):
    """Convert world-frame xyz/xyzw joints to PICO Unity coordinates."""
    import mujoco

    unity = aligned.copy()
    unity[:, :3] = aligned[:, [0, 2, 1]] * [1, 1, -1]
    to_unity = np.array([1, -1, 0, 0]) / np.sqrt(2)
    rotation = np.empty(4)
    for i, joint in enumerate(aligned):
        mujoco.mju_mulQuat(rotation, to_unity, joint[[6, 3, 4, 5]])
        unity[i, 3:] = rotation[[1, 2, 3, 0]]
    return unity

"""Exercise installed dataset tools without loading the recorder or controller."""
import importlib
import importlib.abc
import math
import sys
from types import SimpleNamespace
import numpy as np


class RejectRuntimeDependency(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path, target=None):
        if fullname.partition('.')[0] in {'sim2real', 'robot_recorder', 'robot_wbc'}:
            raise ImportError('Unexpected runtime dependency: '+fullname)


sys.meta_path.insert(0, RejectRuntimeDependency())
for name in ('audit','observation','lerobot_adapters','lerobot_config',
             'lerobot_convert','lerobot_format','lerobot_task','lerobot_viewer',
             'viewer_data','viewer_geometry'):
    importlib.import_module('robot_dataset_tools.'+name)

from robot_common.rotations import human_rotation_matrix
from robot_dataset_tools.lowstate import low_state_to_robot_state
from robot_dataset_tools.audit import observe_message, validity
from robot_dataset_tools.viewer_geometry import load_robot, load_visual_asset
from robot_description import MODELS
import mujoco
from scipy.spatial.transform import Rotation
from robot_description.motion_contracts import RPD_G1_JOINT_NAMES
from robot_description.hands import joint_names

# Body topic names belong to publishers. Verify by the recorded schema, including
# an untracked hand that does not invalidate the rest of the motion.
topic = '/lab/pose'
capture = {'topics': {topic: {'type': 'robot_interfaces/msg/HumanBodyInput'}}}
frame = SimpleNamespace(sample_timestamp_ns=42, left_hand_valid=False, right_hand_valid=True,
                        joint_poses=[0., 0., 0., 0., 0., 0., 1.] * 24)
observed = observe_message(topic, frame, capture)
assert observed.valid and observed.source_clock == 42 and not observed.fields['left_hand_valid']
frame.joint_poses[6] = 0.
assert not validity(topic, frame, capture)

# An archived platform is auditable even when the original vendor package is absent.
profile = dict(platform=True, robot='demo_bot', asset='demo_bot_2dof', joint_names=['hip', 'knee'])
sample = SimpleNamespace(robot=profile['robot'], source_kind='robot', joint_names=list(profile['joint_names']),
    stream_id='10bdfdd1-dd34-44ee-9b26-9d7034185582', sequence=42, source_tick=5, source_monotonic_ns=100,
    header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=2)), sim_time_valid=False, sim_time_ns=0,
    joint_pos=[0., 0.2], joint_vel=[0., 0.], root_quat_wxyz=[1., 0., 0., 0.],
    projected_gravity_b=[0., 0., -1.], base_ang_vel_b=[0., 0., 0.])
assert validity('/robot/state', sample, profile)
assert not validity('/sim/robot/state', sample, profile)
sample.source_kind, sample.sim_time_valid = 'simulator', True
assert validity('/sim/robot/state', sample, profile)
sample.joint_names.reverse()
assert not validity('/sim/robot/state', sample, profile)
sample.joint_names.reverse()
sample.q_target, sample.kp, sample.kd = [0., 0.], [10., 10.], [.4, .4]
assert validity('/sim/robot/action', sample, profile)
sample.kd.pop()
assert not validity('/sim/robot/action', sample, profile)
sample.schema_version, sample.asset = 2, profile['asset']
assert validity('/robot/reference', sample, profile)
sample.asset = 'another_robot'
assert not validity('/robot/reference', sample, profile)

from robot_common.ros.messages import hand_state_from_message
sample.name, sample.source_kind = 'gripper', 'robot'
sample.joint_names = ['bend', 'spread']
sample.motor_feedback_valid, sample.position_raw = True, [5, 15]
assert validity('/hand/gripper/state', sample, profile)
assembled = dict(profile, hand_id='two_axis', hand_joints={'left': ['bend', 'spread']})
sample.name = 'left_hand'
for channel in ('state', 'command', 'action'):
    assert validity(f'/hand/left/{channel}', sample, assembled)
    assert not validity(f'/hand/right/{channel}', sample, assembled)
    sample.joint_names.reverse()
    assert not validity(f'/hand/left/{channel}', sample, assembled)
    sample.joint_names.reverse()
sample.joint_vel = []
assert validity('/hand/left/state', sample, assembled)
sample.joint_vel = [0., 0.]
sample.position_min_rad, sample.position_max_rad = [0., -.4], [1., .4]
sample.hand_id, sample.side, sample.driver = 'two_axis', 'left', 'demo'
assert validity('/hand/left/capabilities', sample, assembled)
assert not validity('/hand/left/capabilities', sample, dict(assembled, hand_driver='different'))
sample.sensor, sample.rows, sample.columns, sample.pressure_pa, sample.force_xyz_n = 'pad', 1, 2, [10., 15.], []
assert validity('/hand/left/tactile', sample, assembled)
sample.columns += 1
assert not validity('/hand/left/tactile', sample, assembled)
sample.name = 'gripper'
snapshot = hand_state_from_message(sample, expected_robot='demo_bot', expected_name='gripper',
    expected_joint_names=['bend', 'spread'])
assert snapshot.motor_feedback_valid and snapshot.position_raw == (5, 15)
sample.joint_names.reverse()
with np.testing.assert_raises(ValueError):
    hand_state_from_message(sample, expected_robot='demo_bot', expected_name='gripper',
        expected_joint_names=['bend', 'spread'])
sample.position_raw.pop()
assert not validity('/hand/gripper/state', sample, profile)

# A world-to-body rotation must retain the established WXYZ gravity convention.
message = SimpleNamespace(tick=123,
    imu_state=SimpleNamespace(quaternion=[math.sqrt(.5),0,math.sqrt(.5),0], gyroscope=[1,2,3]),
    motor_state=[SimpleNamespace(q=float(i),dq=-float(i)) for i in range(35)])
state=low_state_to_robot_state(message,range(29),1.)
np.testing.assert_allclose(state.joint_pos,np.arange(29))
np.testing.assert_allclose(state.joint_vel,-np.arange(29))
np.testing.assert_allclose(state.projected_gravity_b,[1,0,0],atol=1e-6)
assert state.source_tick==123
np.testing.assert_allclose(human_rotation_matrix(np.array([[1,0,0,0,1,0]]),(1,6)),np.eye(3)[None])
# Load shared installed assets for both assemblies, without starting physics or a viewer.
for hands in (False,True):
    robot,_=load_robot(hands,load_meshes=False)
    expected=set(RPD_G1_JOINT_NAMES)
    if hands:
        expected.update(joint_names('left_hand'));expected.update(joint_names('right_hand'))
    assert set(robot.actuated_joint_names)==expected,(hands,robot.actuated_joint_names)
    # Independent FK comparison catches incorrect link origins and mimic couplings.
    model=mujoco.MjModel.from_xml_path(str(MODELS/'g1/simulation/empty.xml'))
    data=mujoco.MjData(model);data.qpos[:7]=[0,0,0,1,0,0,0]
    positions={name:.01*(i+1) for i,name in enumerate(robot.actuated_joint_names)}
    transforms={robot.base_link:np.eye(4)}
    for joint in robot.joint_map.values():
        local=joint.origin.copy()
        if joint.type=='revolute':
            angle=positions[joint.name] if joint.mimic is None else (
                positions[joint.mimic.joint]*joint.mimic.multiplier+joint.mimic.offset)
            local[:3,:3]=local[:3,:3]@Rotation.from_rotvec(joint.axis*angle).as_matrix()
            index=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,joint.name)
            data.qpos[model.jnt_qposadr[index]]=angle
        transforms[joint.child]=transforms[joint.parent]@local
    mujoco.mj_kinematics(model,data)
    for name,transform in transforms.items():
        index=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,name)
        np.testing.assert_allclose(transform[:3,3],data.xpos[index],atol=1e-7)
        np.testing.assert_allclose(transform[:3,:3],data.xmat[index].reshape(3,3),atol=1e-7)
_,_,meshes=load_visual_asset(False)
assert meshes and all(np.isfinite(vertices).all() and len(faces) for _,vertices,faces in meshes)
assert not any(name=='sim2real' or name.startswith('sim2real.') for name in sys.modules)
print('Independent dataset tool imports, LowState mapping and shared model assets passed')

# Native logs carry the actual per-machine motor order, including sparse IDs.
from robot_dataset_tools.lerobot_layout import bind_recording
from robot_dataset_tools.lerobot_adapters import adapt
import json
from pathlib import Path
import subprocess
import yaml
template = yaml.safe_load((Path(__file__).resolve().parents[4] / 'configs/robots/g1/export.yaml').read_text())
program = MODELS.parents[2] / 'lib/robot_description/robot_profile'
robot_id = 'g1'
info = json.loads(subprocess.check_output([program, 'describe', robot_id, '--hand', 'none']))
info["motor_ids"][4:6] = [5, 4]
metadata = dict(robot=robot_id, asset=info['asset'], joint_names=info['joints'],
                motor_ids=info['motor_ids'], topics={'/lowstate': {}})
layout = bind_recording(template, metadata, 'real')['layout']
values, valid, errors = adapt('lowstate', message, 'body_state', layout)
assert not errors and all(valid.values())
np.testing.assert_allclose(values['joint_pos'], info['motor_ids'])
model, _ = load_robot(False, load_meshes=False, layout=layout)
assert set(model.actuated_joint_names) == set(info['joints'])
with np.testing.assert_raises(ValueError):
    bind_recording(template, dict(metadata, robot="lab_bot", motor_ids=None), 'real')
for invalid in ([0]*len(info['joints']), [-1]+info['motor_ids'][1:], [35]+info['motor_ids'][1:]):
    with np.testing.assert_raises(ValueError):
        bind_recording(template, dict(metadata, motor_ids=invalid), 'real')
with np.testing.assert_raises(ValueError):
    load_robot(False, load_meshes=False, layout=dict(layout, asset='wrong_asset'))

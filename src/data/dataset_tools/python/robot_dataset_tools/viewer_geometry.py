"""Viser geometry and pure kinematics; the XML is an asset, not a physics runtime."""
import json
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from robot_description.human_kinematics import HumanHandKinematics, HAND_PARENTS

from robot_description import MODELS
from robot_dataset_tools.lerobot_layout import legacy_layout, display_hands
BODY_PARENTS = (-1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19, 20, 21)
# Recorded XRobot wrist axes -> the neutral SMPL-H hand joint frame. Display only.
WRIST_TO_SMPL = np.diag([-1., 1., -1.])


def quat_wxyz(matrix):
    return Rotation.from_matrix(matrix).as_quat()[[3, 0, 1, 2]]


def _transform(element):
    matrix = np.eye(4)
    matrix[:3, 3] = np.fromstring(element.get('pos', '0 0 0'), sep=' ')
    q = np.fromstring(element.get('quat', '1 0 0 0'), sep=' ')
    matrix[:3, :3] = Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()
    return matrix


def _primitive(geom, default_type):
    import trimesh
    kind = geom.get('type', default_type)
    size = np.fromstring(geom.get('size', ''), sep=' ')
    if kind == 'box' and len(size) == 3:
        return trimesh.creation.box(extents=size * 2)
    if kind == 'sphere' and len(size):
        return trimesh.creation.icosphere(radius=size[0])
    if kind in ('capsule', 'cylinder') and len(size) and 'fromto' in geom.attrib:
        ends = np.fromstring(geom.attrib['fromto'], sep=' ').reshape(2, 3)
        return trimesh.creation.cylinder(radius=size[0], segment=ends)
    return None


def registered_model(layout, has_hands):
    # Resolve only through the installed registry. An archive cannot provide a
    # filename or redirect the viewer to a different assembly with the same DOF.
    robot = layout['robot']
    hand = layout.get('hand_id') or 'none'
    legacy = not layout.get('asset')
    if legacy and robot != legacy_layout()['robot']:
        raise ValueError('Missing recorded assembly identity')
    if not all(re.fullmatch('[a-z][a-z0-9_]{0,63}', key) for key in (robot, hand)):
        raise ValueError('Invalid recorded assembly identity')
    program = MODELS.parents[2] / 'lib/robot_description/robot_profile'
    args = [program, 'describe', robot]
    if not legacy or not has_hands:
        args.extend(['--hand', hand])
    try:
        result = subprocess.run(args, capture_output=True, text=True, check=True, timeout=5)
        profile = json.loads(result.stdout)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        raise ValueError('Install the recorded assembly or supply its MJCF via --robot-model') from exc
    asset = profile['hand_asset'] or profile['asset']
    hands = display_hands({'hand_joints': {k: v['joints'] for k, v in profile['hand_sides'].items()}})
    if ((not legacy and asset != layout['asset']) or profile['robot'] != robot or
            profile['joints'] != list(layout['joint_names']) or
            (has_hands and hands != display_hands(layout)) or not profile['simulation_model']):
        raise ValueError('Installed assembly differs from recording. Supply the recorded MJCF via --robot-model')
    return Path(profile['simulation_model'])


def read_model(path, parents=()):
    path = path.resolve()
    if path in parents or len(parents) >= 16:
        raise ValueError('Recursive MJCF include')
    source = ET.parse(path).getroot()
    for include in source.findall('include'):
        child = read_model(path.parent / include.attrib['file'], (*parents, path))
        index = list(source).index(include)
        source.remove(include)
        source[index:index] = list(child)
    return source


def load_robot(has_hands=True, load_meshes=True, model=None, layout=None):
    """Read the shared MJCF link tree and meshes; no physics or URDF runtime."""
    if layout is None and model is None:
        layout = legacy_layout()
    path = Path(model) if model else registered_model(layout, has_hands)
    source = read_model(path)
    default = source.find('default/joint')
    axis = default.get('axis', '0 0 1') if default is not None else '0 0 1'
    geom = source.find('default/geom')
    geom_type = geom.get('type', 'sphere') if geom is not None else 'sphere'
    compiler = source.find('compiler')
    directory = path.parent / (compiler.get('meshdir', '') if compiler is not None else '')
    mesh_paths = {m.attrib['name']: (directory / m.attrib['file']).resolve()
                  for m in source.findall('asset/mesh')}
    coupling = {j.attrib['joint1']: j.attrib for j in source.findall('equality/joint')}
    root = source.find('worldbody/body')
    if root is None:
        raise ValueError('Missing robot root in MJCF')
    robot = SimpleNamespace(base_link=root.attrib['name'], joint_map={},
                            actuated_joint_names=[], meshes=[])
    hand_links = {'left': set(), 'right': set()}

    def visit(body, parent=None, hand=None):
        name = body.attrib['name']
        for side in ('left', 'right'):
            names = layout['hand_joints'].get(side, ()) if layout else ()
            if any(j.get('name') in names for j in body.findall('joint')):
                hand = side
        if hand and not has_hands:
            return
        if hand:
            hand_links[hand].add(name)
        if parent is not None:
            joints = body.findall('joint')
            if len(joints) > 1:
                raise ValueError('Viewer asset expects at most one hinge per body')
            j = joints[0] if joints else None
            if j is not None and (j.get('type', 'hinge') != 'hinge' or j.get('pos', '0 0 0') != '0 0 0'):
                raise ValueError('Unsupported joint in pinned viewer asset')
            joint = SimpleNamespace(name=j.attrib['name'] if j is not None else name+'_fixed',
                type='revolute' if j is not None else 'fixed', parent=parent, child=name,
                origin=_transform(body), axis=np.fromstring(j.get('axis', axis), sep=' ') if j is not None else None,
                mimic=None)
            if joint.name in coupling:
                c = coupling[joint.name]
                coefficients = np.fromstring(c['polycoef'], sep=' ')
                if np.any(coefficients[2:] != 0):
                    raise ValueError('Nonlinear finger coupling is unsupported')
                joint.mimic = SimpleNamespace(joint=c['joint2'], multiplier=coefficients[1], offset=coefficients[0])
            if j is not None and joint.mimic is None:
                robot.actuated_joint_names.append(joint.name)
            robot.joint_map[joint.name] = joint
        if load_meshes:
            import trimesh
            for geom in body.findall('geom'):
                if geom.get('class') == 'collision':
                    continue
                if 'mesh' in geom.attrib:
                    mesh = trimesh.load_mesh(mesh_paths[geom.attrib['mesh']], process=False)
                else:
                    mesh = _primitive(geom, geom_type)
                    if mesh is None:
                        continue
                mesh.apply_transform(_transform(geom))
                robot.meshes.append((name, mesh.vertices, mesh.faces))
        for child in body.findall('body'):
            visit(child, name, hand)

    visit(root)
    if layout:
        expected = list(layout['joint_names'])
        if has_hands:
            for side in display_hands(layout).values():
                expected.extend(side)
        if sorted(robot.actuated_joint_names) != sorted(expected):
            raise ValueError('Model joints differ from recorded assembly')
    return robot, hand_links


def load_visual_asset(has_hands, model=None, layout=None):
    """Load once; Action and State share immutable model and mesh data."""
    robot, hands = load_robot(has_hands, model=model, layout=layout)
    return robot, hands, robot.meshes


class RobotVisual:
    def __init__(self, server, name, color, asset):
        self.robot, self.hand_links, meshes = asset
        self.root = server.scene.add_frame('/' + name, show_axes=False)
        # Upload geometry once in the link hierarchy. At playback, transmit only
        # joint rotations; the browser propagates the fixed link offsets.
        self.frames = {}
        self.paths = {self.robot.base_link: '/' + name + '/base'}
        self.frames[self.robot.base_link] = server.scene.add_frame(self.paths[self.robot.base_link], show_axes=False)
        pending = list(self.robot.joint_map.values())
        while pending:
            ready = [joint for joint in pending if joint.parent in self.paths]
            if not ready:
                raise ValueError('Robot links do not form a rooted tree')
            for joint in ready:
                # Compact scene paths avoid sending repeated long joint names.
                self.paths[joint.child] = self.paths[joint.parent] + '/j' + str(len(self.frames))
                self.frames[joint.child] = server.scene.add_frame(self.paths[joint.child], show_axes=False,
                    position=joint.origin[:3, 3], wxyz=quat_wxyz(joint.origin[:3, :3]))
                pending.remove(joint)
        self.hinges = [joint for joint in self.robot.joint_map.values() if joint.type == 'revolute']
        self.origins = Rotation.from_matrix(np.array([joint.origin[:3, :3] for joint in self.hinges]))
        self.axes = np.array([joint.axis for joint in self.hinges])
        self._hand_visible = None
        self.display_faces = 0
        for i, (parent, vertices, faces) in enumerate(meshes):
            self.display_faces += len(faces)
            server.scene.add_mesh_simple(f'{self.paths[parent]}/mesh_{i}', vertices,
                faces, color=color, material='toon3', cast_shadow=False, receive_shadow=False)
        server.scene.add_label('/' + name + '/label', name.title(), position=(0, 0, 1.1))

    def update(self, positions, root_position, root_quaternion, hand_visible):
        self.root.position = root_position
        self.root.wxyz = root_quaternion / np.linalg.norm(root_quaternion)
        angles = np.array([positions[j.name] if j.mimic is None else
            positions[j.mimic.joint] * j.mimic.multiplier + j.mimic.offset for j in self.hinges])
        quaternions = (self.origins * Rotation.from_rotvec(self.axes * angles[:, None])).as_quat()[:, [3, 0, 1, 2]]
        for joint, quaternion in zip(self.hinges, quaternions):
            self.frames[joint.child].wxyz = quaternion
        if hand_visible != self._hand_visible:
            for side, links in self.hand_links.items():
                for link in links:
                    self.frames[link].visible = hand_visible[side]
            self._hand_visible = dict(hand_visible)


class HumanVisual:
    def __init__(self, server, model_path):
        self.root = server.scene.add_frame('/human', show_axes=False)
        self.lines = server.scene.add_line_segments('/human/bones', points=np.zeros((23, 2, 3)),
                                                    colors=(70, 200, 145), line_width=4.)
        self.points = server.scene.add_point_cloud('/human/joints', points=np.zeros((24, 3)),
                                                   colors=(70, 200, 145), point_size=.018)
        self.axes = [server.scene.add_frame(f'/human/axes/{i}', axes_length=.08,
                      axes_radius=.002, visible=False) for i in range(24)]
        self.hand_lines = {side: server.scene.add_line_segments('/human/' + side,
            points=np.zeros((20, 2, 3)), colors=(245, 200, 70), line_width=3., visible=False)
            for side in ('left', 'right')}
        self.label = server.scene.add_label('/human/label', 'Human')
        self.hand_fk = HumanHandKinematics(model_path) if Path(model_path).is_file() else None

    def update(self, values, offset, hand_visible, show_axes):
        poses = values[:168].reshape(24, 7)
        positions, quaternions = poses[:, :3], poses[:, 3:]
        # Quaternions are xyzw in the dataset, wxyz in Viser.
        rotations = Rotation.from_quat(quaternions).as_matrix()
        self.root.position = offset
        self.label.position = positions[0] + (0, 0, 1.1)
        self.lines.points = np.array([[positions[parent], positions[j]]
            for j, parent in enumerate(BODY_PARENTS) if parent >= 0], dtype=np.float32)
        self.points.points = positions.astype(np.float32)
        for frame, position, quaternion in zip(self.axes, positions, quaternions):
            frame.visible = show_axes
            if show_axes:
                frame.position = position
                frame.wxyz = quaternion[[3, 0, 1, 2]] / np.linalg.norm(quaternion)
        self.hand_errors = []
        for side, start, wrist in (('left', 168, 20), ('right', 258, 21)):
            line = self.hand_lines[side]
            line.visible = bool(self.hand_fk and hand_visible[side])
            if not line.visible:
                continue
            try:
                pose = values[start:start + 90].reshape(15, 6)
                joints, rotations_local = self.hand_fk.joint_transforms(pose, side)
                tips = joints[self.hand_fk._terminal] + np.einsum('nij,nj->ni',
                    rotations_local[self.hand_fk._terminal], self.hand_fk.tip_offsets[side])
                segments = [[np.zeros(3) if parent < 0 else joints[parent], joints[j]]
                            for j, parent in enumerate(HAND_PARENTS)]
                segments += [[joints[j], tip] for j, tip in zip(self.hand_fk._terminal, tips)]
                points = np.asarray(segments)
                line.points = ((points @ (rotations[wrist] @ WRIST_TO_SMPL).T)
                               + positions[wrist]).astype(np.float32)
            except ValueError as exc:
                line.visible = False
                self.hand_errors.append(f'{side}: {exc}')

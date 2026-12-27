"""Offline synchronized LeRobot playback in Viser, with pure forward kinematics."""
from pathlib import Path
from queue import SimpleQueue, Empty
from collections import deque
import time
import os

import numpy as np
import viser

from robot_dataset_tools.viewer_data import DatasetReader
from robot_dataset_tools.viewer_geometry import RobotVisual, HumanVisual, load_visual_asset
from robot_dataset_tools.lerobot_adapters import HUMAN_COMPONENTS

DEFAULT_HUMAN_MODEL = Path(os.environ.get('ROBOT_SMPLH_MODEL', 'checkpoints/body_models/smplh/SMPLH_NEUTRAL.npz')).expanduser()
STATE_ROOT_POSITION = (0., 0., .8)  # Display anchor, not a recorded world position.
STATUS_TEXT = {'ok': '有效', 'missing': '缺失', 'invalid': '无效', 'stale': '超时 / 保留原值', 'unknown': '质量未知'}


def frame_poses(reader, frame):
    """Resolve names and quality once for one shared dataset frame. No rendering."""
    if not 0 <= frame < reader.count:
        raise IndexError(frame)
    def values(feature, names):
        return reader.values(feature, frame, names)
    root = values('action', ['root.' + a for a in 'xyz'])
    anchored = reader.usable(['robot.reference.root_pos_w'], frame)
    result = {}
    for kind, feature, prefix in (('action', 'action', 'robot.reference'),
                                  ('state', 'observation.state', 'robot.state')):
        joints = reader.joints
        q = values(feature, ['q.' + j.removesuffix('_joint') for j in joints])
        valid = reader.usable([prefix + '.joint_pos'], frame)
        if kind == 'action':
            quaternion = values(feature, ['root.q' + a for a in 'wxyz'])
            valid = valid and anchored and reader.usable([prefix + '.root_quat_wxyz'], frame)
            valid = valid and np.linalg.norm(quaternion) > 1e-8
        else:
            quaternion, orientation_valid = reader.state_quaternion(frame)
            valid = valid and orientation_valid
        hand_valid = {side: side in reader.layout['hand_joints'] and reader.usable([
            f'robot.reference.{side}_joint_pos' if kind == 'action'
            else f'robot.hands.{side}.state.joint_pos'], frame) for side in ('left', 'right')}
        # State has no world translation: keep its display anchor fixed.
        result[kind] = dict(positions=dict(zip(joints, q)), quaternion=quaternion,
            root=root.copy() if kind == 'action' else np.array(STATE_ROOT_POSITION), valid=bool(valid), hands=hand_valid)
    has_human = 'observation.human' in reader.arrays
    human = values('observation.human', HUMAN_COMPONENTS) if has_human else np.zeros(len(HUMAN_COMPONENTS))
    valid = has_human and reader.usable(['human.aligned.joint_poses'], frame)
    valid = valid and np.all(np.linalg.norm(human[:168].reshape(24, 7)[:, 3:], axis=1) > 1e-8)
    result['human'] = dict(values=human, valid=bool(valid), hands={side: has_human and reader.usable([
        f'human.aligned.{side}_hand_rot6d_local'], frame) for side in ('left', 'right')})
    return result


class DatasetViewer:
    """The run thread owns decoding/rendering; network callbacks only enqueue commands."""
    def __init__(self, reader, host='127.0.0.1', port=8083, human_model=DEFAULT_HUMAN_MODEL, robot_model=None):
        self.reader = reader
        asset = load_visual_asset(reader.has_hands, robot_model, reader.layout)
        if set(asset[0].actuated_joint_names) != set(reader.joints):
            raise ValueError('Viewer model and recording joint names disagree')
        self.server = viser.ViserServer(host=host, port=port, label='LeRobot Dataset Viewer')
        if self.server.get_port() != port:
            self.server.stop()
            raise OSError(f'Port {port} is busy; choose --port explicitly')
        self.commands = SimpleQueue()
        self.frame = 0
        self.playing = False
        self.speed = 1.
        self.loop = False
        self.layout = '并排'
        self.show = dict(action=True, state=True, human=True)
        self.show_axes = False
        self.selected_joint = reader.joints[0]
        self.playback_times = deque(maxlen=60)
        self.server.gui.configure_theme(control_layout='fixed', control_width='large', show_share_button=False)
        self.server.scene.set_up_direction('+z')
        self.server.scene.configure_default_lights(cast_shadow=False)
        self.server.scene.add_grid('/grid', plane='xy', width=12, height=12, cell_size=.5, shadow_opacity=0.)
        self.robots = {
            'action': RobotVisual(self.server, 'action', (240, 155, 65), asset),
            'state': RobotVisual(self.server, 'state', (75, 155, 235), asset)}
        self.human = HumanVisual(self.server, human_model)
        self.server.on_client_connect(self._camera)
        self._gui()
        self.render()

    def _camera(self, client):
        client.camera.up_direction = (0, 0, 1)
        client.camera.position = (4.8, -1., 2.5)
        client.camera.look_at = (0, 0, .85)
        client.camera.fov = .8

    def _change(self, handle, command):
        @handle.on_update
        def changed(event):
            if event.client is not None:
                self.commands.put((command, event.target.value))

    def _button(self, label, command, value=None):
        handle = self.server.gui.add_button(label)
        @handle.on_click
        def clicked(event):
            self.commands.put((command, value))
        return handle

    def _gui(self):
        gui = self.server.gui
        gui.add_markdown(f'## {self.reader.root.name}\n橙色 **Action** · 蓝色 **State** · 绿色 **Human**')
        self.status = gui.add_markdown('加载中…')
        with gui.add_folder('播放', expand_by_default=True):
            self.episode_control = gui.add_dropdown('Episode', tuple(str(e['episode_index']) for e in self.reader.episodes))
            self._change(self.episode_control, 'episode')
            self.play_control = gui.add_checkbox('播放', False)
            self._change(self.play_control, 'playing')
            self.slider = gui.add_slider('帧', 0, max(1, self.reader.count - 1), 1, 0)
            self._change(self.slider, 'frame')
            self.frame_input = gui.add_number('跳到帧', 0, min=0, max=self.reader.count - 1, step=1)
            self._change(self.frame_input, 'frame')
            self._button('上一帧', 'step', -1)
            self._button('下一帧', 'step', 1)
            speed = gui.add_dropdown('速度', ('0.25', '0.5', '1', '2'), initial_value='1')
            self._change(speed, 'speed')
            loop = gui.add_checkbox('循环当前 Episode', False)
            self._change(loop, 'loop')
            self._button('下一处异常', 'anomaly')
            self.quality_image = gui.add_image(np.zeros((20, 512, 3), np.uint8), label='质量时间轴', format='png')
            gui.add_markdown('红：缺失 · 橙：无效 · 黄：超时 · 灰：质量未知 · 白线：当前帧')
        with gui.add_folder('场景', expand_by_default=False):
            layout = gui.add_dropdown('布局', ('并排', '叠加'))
            self._change(layout, 'layout')
            for kind in self.show:
                toggle = gui.add_checkbox(kind.title(), True)
                self._change(toggle, kind)
            axes = gui.add_checkbox('Human 关节坐标轴', False)
            self._change(axes, 'axes')
            self._button('重置相机', 'camera')
            gui.add_markdown('State 根位置固定为 (0, 0, 0.8) m，按重力方向显示倾斜，无法恢复全局航向。并排布局仅增加显示偏移。')
            if self.human.hand_fk is None:
                gui.add_markdown('**缺少 SMPL-H 模板：只显示人体骨架，隐藏人体手指。** 使用 --human-model 指定模板。')
            else:
                gui.add_markdown('Human：原始关节位置/旋转；手指使用原始局部旋转和 SMPL-H 模板骨长，仅用于显示。')
        with gui.add_folder('关节数值 · rad', expand_by_default=False):
            options = tuple(self.reader.joints)
            joint = gui.add_dropdown('关节', options, initial_value=self.selected_joint)
            self._change(joint, 'joint')
            self.joint_text = gui.add_markdown('')
        with gui.add_folder('Head RGB · 同帧', expand_by_default=True):
            self.video_status = gui.add_markdown('')
            self.video = gui.add_image(np.zeros((480, 640, 3), np.uint8), format='jpeg')
        with gui.add_folder('当前帧数据质量', expand_by_default=False):
            self.quality_text = gui.add_markdown('')
            gui.add_markdown(f'质量报告：`{self.reader.archive or "未找到，无法区分占位值和有效值"}`')
        self._quality_strip()

    def _quality_strip(self):
        r = self.reader
        self.strip = np.full((20, 512, 3), (50, 110, 80) if r.report else (100, 100, 100), np.uint8)
        for kind, color in (('stale', (220, 190, 40)), ('invalid', (240, 135, 40)), ('missing', (220, 70, 65))):
            for field, flags in r.quality.items():
                if not r.has_hands and ('robot.hands.' in field or field in (
                    'robot.reference.left_joint_pos', 'robot.reference.right_joint_pos')):
                    continue
                for start, end in flags.get(kind, []):
                    a, b = int(start / r.count * 512), int(np.ceil(end / r.count * 512))
                    self.strip[:, a:b] = color

    def render(self):
        r, f = self.reader, self.frame
        poses = frame_poses(r, f)
        camera_status = r.status('camera.head_rgb', f)
        video_error = None
        image = None
        if camera_status not in ('missing', 'invalid'):
            try:
                image = r.image(f)
            except (ValueError, OSError) as exc:
                video_error = str(exc)
        # Geometry, video and labels all come from this one frame. Publish together.
        with self.server.atomic():
            for kind, visual in self.robots.items():
                data = poses[kind]
                visual.root.visible = self.show[kind] and data['valid']
                if visual.root.visible:
                    offset = np.array([0., -1.3 if kind == 'action' else 0., 0.]) if self.layout == '并排' else np.zeros(3)
                    visual.update(data['positions'], data['root'] + offset, data['quaternion'], data['hands'])
            human = poses['human']
            self.human.root.visible = self.show['human'] and human['valid']
            if self.human.root.visible:
                self.human.update(human['values'], np.array([0., 1.3, 0.]) if self.layout == '并排' else np.zeros(3),
                                  human['hands'], self.show_axes)
            paused_status = r.status('human.aligned.paused', f)
            paused = ('是' if r.arrays['recording.paused'][f, 0] else '否') if paused_status not in ('missing', 'invalid') else '未知'
            measured = ((len(self.playback_times) - 1) / (self.playback_times[-1] - self.playback_times[0])
                        if len(self.playback_times) > 1 else None)
            rate = f'{measured:.1f} Hz' if self.playing and measured is not None else '—'
            self.status.content = (f'**Episode {r.episodes[r.episode]["episode_index"]} · Frame {f} / {r.count - 1}**\n\n'
                f'时间 {f / r.fps:.3f} s · 数据 {r.fps:g} Hz · 播放生成 {rate}'
                f'\n\n录制 paused：{paused} · State 根位置：固定 (0, 0, 0.8) m'
                + ('\n\n**未找到质量报告：零值是否为占位值未知。**' if not r.report else ''))
            self.slider.value = f
            self.frame_input.value = f
            strip = self.strip.copy()
            x = min(511, int(f / r.count * 512))
            strip[:, x:x + 2] = 255
            self.quality_image.image = strip
            self.video.visible = image is not None
            if image is not None:
                self.video.image = image
            self.video_status.content = f'Frame {f} · {f / r.fps:.3f} s · ' + (
                f'视频解码失败：{video_error}' if video_error else STATUS_TEXT[camera_status])
            self._joint_status(poses)
            issues = []
            for field in r.quality:
                status = r.status(field, f)
                if status != 'ok':
                    issues.append(f'- `{field}`：{STATUS_TEXT[status]}')
            if self.human.root.visible:
                issues += [f'- Human 手指：{message}' for message in self.human.hand_errors]
            for kind in ('action', 'state', 'human'):
                if not poses[kind]['valid']:
                    issues.append(f'- {kind.title()}：姿态缺失或无效，已隐藏')
            self.quality_text.content = '\n'.join(issues) or ('当前帧各项有效。' if r.report else '质量未知。')

    def _joint_status(self, poses):
        name = self.selected_joint
        side = next((s for s, joints in self.reader.layout['hand_joints'].items() if name in joints), None)
        values = {}
        for kind in ('action', 'state'):
            pose = poses[kind]
            values[kind] = pose['positions'][name] if pose['valid'] and (side is None or pose['hands'][side]) else None
        def number(value):
            return '缺失 / 无效' if value is None else f'{value:.5f}'
        delta = values['state'] - values['action'] if all(v is not None for v in values.values()) else None
        self.joint_text.content = (f'Action：{number(values["action"])}\n\nState：{number(values["state"])}'
                                  f'\n\nState − Action：{number(delta)}')

    def command(self, name, value):
        """Run only on playback thread (also directly testable without a browser)."""
        if name == 'episode':
            episode = next(i for i, e in enumerate(self.reader.episodes) if str(e['episode_index']) == value)
            if episode != self.reader.episode:
                self.reader.load_episode(episode)
                self.frame, self.playing = 0, False
                self.slider.max = max(1, self.reader.count - 1)
                self.frame_input.max = self.reader.count - 1
                self._quality_strip()
        elif name in ('frame', 'step', 'anomaly'):
            frame = int(value) if name == 'frame' else self.frame + int(value) if name == 'step' else self.reader.next_anomaly(self.frame)
            if frame is not None:
                self.frame = max(0, min(self.reader.count - 1, frame))
            self.playing = False
        elif name in ('playing', 'loop', 'layout'):
            setattr(self, name, value)
            if name == 'playing' and value and self.frame == self.reader.count - 1:
                self.frame = 0
        elif name == 'speed':
            self.speed = float(value)
        elif name in self.show:
            self.show[name] = value
        elif name == 'axes':
            self.show_axes = value
        elif name == 'joint':
            self.selected_joint = value
        elif name == 'camera':
            for client in self.server.get_clients().values():
                self._camera(client)
        self.play_control.value = self.playing
        if name in ('playing', 'speed', 'frame', 'step', 'episode', 'anomaly'):
            self.playback_times.clear()

    def run(self):
        deadline = time.monotonic()
        try:
            while True:
                dirty = False
                try:
                    while True:
                        name, value = self.commands.get_nowait()
                        self.command(name, value)
                        dirty = True
                        deadline = time.monotonic() + 1 / (self.reader.fps * self.speed)
                except Empty:
                    pass
                now = time.monotonic()
                if self.playing and now >= deadline:
                    if self.frame < self.reader.count - 1:
                        self.frame += 1
                    elif self.loop:
                        self.frame = 0
                    else:
                        self.playing = False
                        self.play_control.value = False
                    dirty = True
                    # Never drop dataset frames, even when rendering is slower than FPS.
                    deadline = max(deadline + 1 / (self.reader.fps * self.speed), now)
                if dirty:
                    self.render()
                    if self.playing:
                        self.playback_times.append(time.monotonic())
                time.sleep(.005)
        finally:
            self.reader.close()
            self.server.stop()


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8083)
    parser.add_argument('--robot-model', type=Path, help='Matching MJCF with one hinge per moving link')
    parser.add_argument('--archive', type=Path, help='Matching conversion archive')
    parser.add_argument('--human-model', type=Path, default=DEFAULT_HUMAN_MODEL)
    args = parser.parse_args()
    DatasetViewer(DatasetReader(args.dataset, args.archive), host=args.host, port=args.port,
                  human_model=args.human_model, robot_model=args.robot_model).run()


if __name__ == '__main__':
    main()

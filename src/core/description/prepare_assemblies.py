"""Expand bundled hand devices into assembly profiles and optional MJCF scenes."""
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(__file__).resolve().parent
output = Path(sys.argv[1])


def assemble(body_model, scene, hand_model, mounts, destination):
    """Attach independent mount bodies at named wrist frames, preserving body motors."""
    model = ET.parse(root / body_model).getroot()
    environment = ET.parse(root / scene).getroot()
    hands = ET.parse(root / hand_model).getroot()
    # Flatten the two mesh directories relative to the installed scene.
    for tree, path in ((model, body_model), (hands, hand_model)):
        meshdir = tree.find('compiler').attrib.pop('meshdir', '.')
        for mesh in tree.findall('asset/mesh'):
            file = Path(path).parent / meshdir / mesh.get('file')
            mesh.set('file', os.path.relpath(file, destination.parent))
    model.find('asset').extend(hands.find('asset'))
    for mount in hands.findall('worldbody/body'):
        spec = mounts[mount.get('name')]
        wrist = model.find(f".//body[@name='{spec['body']}']")
        wrist.remove(wrist.find(f"geom[@name='{spec['replace_geom']}']"))
        wrist.append(mount)
    model.append(environment.find('option'))
    model.find('worldbody').extend(environment.find('worldbody'))
    model.append(hands.find('equality'))
    motors = environment.find('actuator')
    motors.extend(hands.find('actuator'))
    model.append(motors)
    path = output / destination
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(model)
    ET.ElementTree(model).write(path, encoding='unicode')


for path in sorted((root / 'profiles/hands').glob('*.json')):
    profile = json.loads(path.read_text())
    if 'device' in profile:
        device = json.loads((root / 'profiles/devices' / (profile.pop('device') + '.json')).read_text())
        if device.keys() & profile.keys():
            raise ValueError(f'{path}: duplicate device and assembly fields')
        profile.update(device)
    if 'mounts' in profile:
        body = json.loads((root / 'profiles' / (profile['robot'] + '.json')).read_text())
        assemble(body['ik_model'], body['simulation_model'], profile['hand_model'],
                 profile.pop('mounts'), Path(profile['simulation_model']))
    print('R"hand(' + json.dumps(profile) + ')hand",')

"""Prepare the Humaniom-WBC-G1-v1.0 inference pair for the native tracker."""
import argparse
import hashlib
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import yaml

from public_models import ASSETS, ROOT, verify


RELEASE = 'Humaniom-WBC-G1-v1.0'
REVISION = 'f645fd90e65c089cd92e986b553f158468d088a2'
HASHES = {
    'policy.onnx': '06b379aa6590cf9f0507a628543d7cc5f14d83b8c9257f4df23c8e24eb723585',
    'policy.yaml': '8bbe00abdd273afa7fabf29a3f3d305d2daae1c8e67895723c2822e8660809c9',
}
BODY = ROOT / 'src/core/description/models/g1/body/g1-mode_13_15.xml'
BODY_SHA = '44e5334426c21890759f5f43ff5e3b33b9afabdff2ec4285fb459dfcd09313b4'


def kinematics():
    # This pinned MJCF has explicit hinge axes, local quaternions and no
    # inherited joint transforms. The tracker normalizes each quaternion.
    verify(BODY, BODY_SHA)
    root = ET.parse(BODY).find('worldbody/body')
    links = []

    def numbers(text):
        return list(map(float, text.split()))

    def visit(body):
        for child in body.findall('body'):
            link = dict(name=child.attrib['name'], parent=body.attrib['name'],
                        position=numbers(child.get('pos', '0 0 0')),
                        quaternion=numbers(child.get('quat', '1 0 0 0')))
            joint = child.find('joint')
            if joint is not None:
                link.update(joint=joint.attrib['name'], axis=numbers(joint.attrib['axis']),
                            anchor=numbers(joint.get('pos', '0 0 0')), reference=float(joint.get('ref', 0)))
            links.append(link)
            visit(child)

    visit(root)
    return dict(root=root.attrib['name'], links=links, source_xml_sha256=BODY_SHA)


def install(source, destination=ASSETS / RELEASE):
    files = {name: (source / name).read_bytes() for name in HASHES}
    for name, digest in HASHES.items():
        if hashlib.sha256(files[name]).hexdigest() != digest:
            raise ValueError(f'SHA256 mismatch: {source / name}. Expected {RELEASE}.')
    # Keep the original release pair byte-for-byte. Only the native entry
    # point needs the additional tensor contract and FK asset.
    deployment = dict(robot='g1', kinematics='kinematics.yaml',
                      inputs=[dict(name='policy', size=535), dict(name='command', size=304),
                              dict(name='feedback', size=288)],
                      outputs=[dict(name='action', size=29)])
    extra = yaml.safe_dump(dict(model_path='policy.onnx', deployment=deployment), sort_keys=False)
    files['deploy.yaml'] = files['policy.yaml'] + extra.encode()
    files['kinematics.yaml'] = yaml.safe_dump(kinematics(), sort_keys=False).encode()
    hashes = dict(HASHES)
    for name in ('deploy.yaml', 'kinematics.yaml'):
        hashes[name] = hashlib.sha256(files[name]).hexdigest()
    files['SHA256SUMS.txt'] = ''.join(f'{digest}  {name}\n' for name, digest in hashes.items()).encode()
    destination.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination) as work:
        pending = []
        for name, data in files.items():
            if (destination / name).exists():
                if (destination / name).read_bytes() != data:
                    raise ValueError(f'Unexpected contents: {destination / name}. Keep custom bundles separate.')
                continue
            (Path(work) / name).write_bytes(data)
            pending.append(name)
        for name in pending:
            (destination / name).hardlink_to(Path(work) / name)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='Directory with the original policy.onnx and policy.yaml')
    try:
        install(parser.parse_args().source)
        print(f'Verified {ASSETS / RELEASE}')
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')

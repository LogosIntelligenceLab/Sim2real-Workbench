"""Attach a single two-axis teaching tool without copying the body MJCF."""
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

root = Path(__file__).parent
model = ET.parse(root / 'simulation.xml')
left = json.loads((root / 'two_axis.json').read_text())['left']
base = model.find('./worldbody/body[@name="base"]')
actuators = model.find('actuator')
for i, name in enumerate(left['joints']):
    limits = f"{left['lower'][i]} {left['upper'][i]}"
    base = ET.SubElement(base, 'body', name=name + '_link', pos='0 0.10 0' if i == 0 else '0 0.06 0')
    ET.SubElement(base, 'joint', name=name, axis='1 0 0' if i == 0 else '0 0 1', range=limits)
    ET.SubElement(base, 'geom', size='.012', fromto='0 0 0 0 .06 0', mass='.03')
    ET.SubElement(actuators, 'position', name=name, joint=name, kp='8', ctrlrange=limits, ctrllimited='true')
model.write(sys.argv[1], encoding='utf-8')

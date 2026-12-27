"""Run one test with a synthetic body registered only in a temporary ament prefix."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def register(prefix):
    share = Path(prefix) / 'share'
    marker = share / 'ament_index/resource_index/robot_bodies/lab_bot'
    marker.parent.mkdir(parents=True)
    marker.write_text('lab_bot')
    package = share / 'lab_bot'
    package.mkdir()
    (package / 'model.xml').touch()
    (package / 'robot.json').write_text(json.dumps(dict(
        schema_version=1, robot='lab_bot', vendor='test', asset='lab_body',
        simulation_model='model.xml', ik_model='model.xml', root_body='pelvis',
        joints=[f'axis_{i}' for i in range(24)])))
    os.environ['AMENT_PREFIX_PATH'] = os.pathsep.join([str(prefix), os.getenv('AMENT_PREFIX_PATH', '')])


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as prefix:
        register(prefix)
        sys.exit(subprocess.call(sys.argv[1:]))

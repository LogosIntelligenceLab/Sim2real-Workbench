"""Run the installed recorder in a test domain without changing workspace profiles."""
import os
from pathlib import Path
import sys


def recorder_overlay(base, root, env):
    base, root = Path(base), Path(root)
    prefix = base/'recorder-overlay'
    marker = prefix/'share/ament_index/resource_index/packages/robot_recorder'
    marker.parent.mkdir(parents=True)
    marker.touch()
    adapter = prefix/'lib/robot_recorder/episode_recorder'
    adapter.parent.mkdir(parents=True)
    recorder = str(root/'install/robot_recorder/lib/robot_recorder/episode_recorder')
    adapter.write_text(f'#!{sys.executable}\n'
        'import os, sys, yaml\nfrom pathlib import Path\n'
        # The Workbench runner sources .env again before ros2 run, which
        # restores the interface XML even if the test parent unset it.
        'if os.environ.get("ROS_LOCALHOST_ONLY") == "1":\n'
        '    os.environ.pop("CYCLONEDDS_URI", None)\n'
        'args=sys.argv[1:];index=args.index("--config")+1\n'
        'profile=yaml.safe_load(Path(args[index]).read_text())\n'
        'profile["ros_domain_id"]=int(os.environ["ROS_DOMAIN_ID"])\n'
        f'config=Path({str(base/"recording.yaml")!r})\n'
        'config.write_text(yaml.safe_dump(profile));args[index]=str(config)\n'
        f'os.execv({recorder!r},[{recorder!r},*args])\n')
    adapter.chmod(0o755)
    return {**env, 'AMENT_PREFIX_PATH':str(prefix)+os.pathsep+env['AMENT_PREFIX_PATH']}

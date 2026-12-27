"""Exercise the installed monitoring service with two independently built drivers."""
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

root = Path(__file__).resolve().parents[2]
demo = root / "out/demo_bot"
robot = root / "scripts/robot.py"
config = demo / "install/demo_bot/share/demo_bot/temperature-demo_bot.yaml"

assert os.environ["SIM2REAL_ROBOT"] == "demo_bot" and os.environ["SIM2REAL_INSTANCE_INTERFACE"] == "lo"
with tempfile.TemporaryDirectory() as temp, ExitStack() as children:
    env = dict(os.environ, XDG_RUNTIME_DIR=temp, SIM2REAL_VOICE_SOCKET=temp+"/voice",
               ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="192")
    provider = subprocess.check_output([sys.executable, robot, "describe", "demo_bot",
                                        "--field", "temperature_provider"], text=True).strip()
    assert provider == "demo_temperature"
    node = root / "install/robot_temperature/lib/robot_temperature/temperature_node"
    args = [node, "--robot", "demo_bot", "--provider", provider, "--config", config, "--log-dir", temp]
    subprocess.run(args + ["--check"], check=True, env=env)
    hand = root / "install/robot_hand/lib/robot_hand/hand_node"
    for cmd in ([hand, "--config", demo/"hand.yaml", "--read-only"], args):
        proc = children.enter_context(subprocess.Popen(cmd, env=env))
        children.callback(proc.terminate)
    end = time.monotonic() + 15
    while time.monotonic() < end:
        reply = subprocess.run([sys.executable, robot, "temperature", "demo_bot"],
                               capture_output=True, env=env)
        if reply.returncode == 0:
            sources = json.loads(reply.stdout)["sources"]
            if all(source["state"] == "online" for source in sources.values()):
                assert sources["body"]["components"][0]["celsius"] == [32., 34.]
                assert sources["tool"]["components"][0]["celsius"] == [31.]
                print("Independent demo body and two-axis hand telemetry passed")
                break
        time.sleep(.1)
    else:
        raise RuntimeError(reply.stdout or reply.stderr)

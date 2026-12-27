"""Compare native ROS output against frozen outputs of the former Python decoder."""
import json
from pathlib import Path
import subprocess
import sys
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from robot_interfaces.msg import PicoBody, VrInput, PicoHeadset, PicoHands, PicoTrackers

cases = json.loads(Path(__file__).with_name("pico_golden.json").read_text())
types = dict(body=PicoBody, controllers=VrInput, headset=PicoHeadset,
             hands=PicoHands, trackers=PicoTrackers)
result = subprocess.run([sys.argv[1]], input="".join(c["input"]+"\n" for c in cases),
                        capture_output=True, text=True, check=True)
rows = result.stdout.splitlines()
assert len(rows) == len(cases)
count = 0
for i, (case, row) in enumerate(zip(cases, rows)):
    native = json.loads(row)
    assert native.keys() == case["expected"].keys(), i
    for kind, wire in native.items():
        message = deserialize_message(bytes.fromhex(wire), types[kind])
        actual = json.loads(json.dumps(message_to_ordereddict(message)))
        assert actual == case["expected"][kind], (i, kind, actual, case["expected"][kind])
        count += 1
print(f"{len(cases)} fixtures, {count} ROS messages: all fields match Python reference")

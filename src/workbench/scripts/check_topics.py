"""Bounded, discovery-only duplicate publisher check before an operator launch."""
import json
import sys
import time

import rclpy
from rclpy.node import Node

rclpy.init(args=[])
node = Node('sim2real_workbench_preflight', start_parameter_services=False)
try:
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
    print(json.dumps({topic: node.count_publishers(topic) for topic in sys.argv[1:]}), flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()

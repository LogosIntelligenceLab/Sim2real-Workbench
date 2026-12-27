"""Bounded, timestamped sensor snapshots for model-specific VLA adapters."""
from collections import deque
import threading
import time


class ObservationCache:
    def __init__(self, capacity=8):
        self.capacity = capacity
        self.lock = threading.Lock()
        self.sources = {}

    def add(self, name, message, stamp_ns, received_ns=None):
        with self.lock:
            self.sources.setdefault(name, deque(maxlen=self.capacity)).append(
                (stamp_ns, received_ns or time.monotonic_ns(), message))

    def snapshot(self, max_age_ns=500_000_000, now_ns=None, target_wall_ns=None):
        now_ns = time.monotonic_ns() if now_ns is None else now_ns
        target_wall_ns = time.time_ns() if target_wall_ns is None else target_wall_ns
        with self.lock:
            result = {}
            for name, values in self.sources.items():
                # Match acquisition time, preserving age and offset for the model adapter.
                stamp, received, message = min(values, key=lambda item: abs(item[0]-target_wall_ns))
                delta = stamp-target_wall_ns
                result[name] = dict(message=message, stamp_ns=stamp, received_ns=received,
                                    offset_ns=delta, valid=(0 <= now_ns-received <= max_age_ns
                                                          and abs(delta) <= max_age_ns))
            return result


class RosObservations:
    """Optional ROS sensor owner. Camera decoding remains in the model adapter."""
    def __init__(self, config):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rosidl_runtime_py.utilities import get_message
        self.rclpy = rclpy
        rclpy.init(args=[])
        self.node = rclpy.create_node('reference_observations')
        self.cache = ObservationCache(config.get('capacity', 8))
        self.max_age_ns = int(config.get('max_age_s', .5)*1e9)
        self.subscriptions = []
        for name, source in config.get('topics', {}).items():
            timestamp = source.get('timestamp', 'header')
            if timestamp not in ('header', 'receive'):
                raise ValueError('Observation timestamp must be header or receive')
            def receive(message, key=name, timestamp=timestamp):
                received = time.monotonic_ns()
                if timestamp == 'receive':
                    stamp_ns = time.time_ns()
                else:
                    stamp = message.header.stamp
                    stamp_ns = stamp.sec*1_000_000_000+stamp.nanosec
                self.cache.add(key, message, stamp_ns, received)
            qos = rclpy.qos.qos_profile_sensor_data
            self.subscriptions.append(self.node.create_subscription(
                get_message(source['type']), source['topic'], receive, qos))
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def snapshot(self):
        return self.cache.snapshot(self.max_age_ns)

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.node.destroy_node()
        self.rclpy.shutdown()

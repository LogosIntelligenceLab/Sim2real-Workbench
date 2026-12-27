#!/usr/bin/env python3
"""Show the latest ROS2 compressed camera frame in a small web page."""

from __future__ import annotations

import argparse
from collections import Counter, deque
from dataclasses import dataclass
import errno
import ipaddress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import select
import socket
import threading
import time
import uuid
from urllib.parse import parse_qs, urlsplit



DEFAULT_HTTP_HOST = "127.0.0.1"
DEFAULT_HTTP_PORT = 8082
_PORT_SEARCH_LIMIT = 1
_FPS_WINDOW_NS = 2_000_000_000
_BOUNDARY = b"frame"
_STREAM_WRITE_TIMEOUT_S = 5.0
DEFAULT_PREVIEW_FPS = 10
DEFAULT_MAX_PREVIEWS = 8
_INDEX = Path(__file__).with_name("camera_viewer.html").read_bytes()


@dataclass(frozen=True)
class JpegSnapshot:
  sequence: int
  receive_timestamp_ns: int
  jpeg: bytes


class LatestJpegFrame:
  def __init__(self) -> None:
    self._condition = threading.Condition()
    self._snapshot: JpegSnapshot | None = None
    self._sequence = 0
    self._receive_times_ns: deque[int] = deque()
    self._last_interval_ns: int | None = None

  def _trim_receive_times(self, now_ns: int) -> None:
    cutoff = now_ns - _FPS_WINDOW_NS
    while self._receive_times_ns and self._receive_times_ns[0] < cutoff:
      self._receive_times_ns.popleft()

  def update(self, jpeg: object) -> JpegSnapshot:
    payload = bytes(jpeg)
    if (
      len(payload) < 4
      or payload[:3] != b"\xff\xd8\xff"
      or payload[-2:] != b"\xff\xd9"
    ):
      raise ValueError("camera payload is not JPEG")
    now_ns = time.monotonic_ns()
    with self._condition:
      self._sequence += 1
      if self._snapshot is not None:
        self._last_interval_ns = now_ns - self._snapshot.receive_timestamp_ns
      self._snapshot = JpegSnapshot(self._sequence, now_ns, payload)
      self._receive_times_ns.append(now_ns)
      self._trim_receive_times(now_ns)
      self._condition.notify_all()
      return self._snapshot

  def latest(self) -> JpegSnapshot | None:
    with self._condition:
      return self._snapshot

  def last_interval_ms(self) -> float | None:
    with self._condition:
      if self._last_interval_ns is None:
        return None
      return self._last_interval_ns / 1_000_000

  def receive_fps(self) -> float:
    now_ns = time.monotonic_ns()
    with self._condition:
      self._trim_receive_times(now_ns)
      if len(self._receive_times_ns) < 2:
        return 0.0
      elapsed_ns = self._receive_times_ns[-1] - self._receive_times_ns[0]
      if elapsed_ns <= 0:
        return 0.0
      return (len(self._receive_times_ns) - 1) * 1_000_000_000 / elapsed_ns

  def wait_after(
    self, sequence: int, timeout_s: float
  ) -> JpegSnapshot | None:
    with self._condition:
      available = self._condition.wait_for(
        lambda: (
          self._snapshot is not None
          and self._snapshot.sequence > sequence
        ),
        timeout=timeout_s,
      )
      return self._snapshot if available else None


def _validated_topic(topic: object) -> str:
  if (
    not isinstance(topic, str)
    or not topic
    or topic != topic.strip()
    or any(character.isspace() for character in topic)
  ):
    raise ValueError(f"camera topic must be a ROS name: {topic!r}")
  return topic


def _positive_int(name: str, value: object) -> int:
  if type(value) is not int or value < 1:
    raise ValueError(f"{name} must be a positive integer")
  return value


def load_viewer_config(path: Path | None, target: str, robot: str | None = None) -> dict:
  if path is None:
    root = Path(os.environ.get("SIM2REAL_WORKSPACE") or Path.cwd())
    robot = robot or os.environ.get("SIM2REAL_ROBOT")
    if not robot:
      return {}
    if not re.fullmatch(r"[a-z][a-z0-9_]{0,63}", robot):
      raise ValueError("invalid robot ID")
    path = root / "configs/local" / robot / "camera/camera-viewer.yaml"
    if not path.is_file():
      path = root / "configs/robots" / robot / "services/camera-viewer.yaml.example"
      if not path.is_file():
        return {}
  import yaml
  config = yaml.safe_load(path.read_text(encoding="utf-8"))
  if not isinstance(config, dict):
    raise ValueError(f"{path}: expected a mapping")
  preferred = config.get("preferred_topics", {})
  labels = config.get("labels", {})
  if not isinstance(preferred, dict) or not isinstance(labels, dict):
    raise ValueError("preferred_topics and labels must be mappings")
  for topic, translations in labels.items():
    _validated_topic(topic)
    if not isinstance(translations, dict) or not all(isinstance(v, str) for v in translations.values()):
      raise ValueError(f"labels for {topic} must map languages to names")
  return {
    "default_topic": _validated_topic(preferred[target]) if target in preferred else None,
    "labels": labels,
    "max_previews": _positive_int("max_previews", config.get("max_previews", DEFAULT_MAX_PREVIEWS)),
    "preview_fps": _positive_int("preview_fps", config.get("preview_fps", DEFAULT_PREVIEW_FPS)),
  }


class PreviewCapacityError(Exception):
  pass


class PreviewPausedError(Exception):
  pass


class CameraStreams:
  """Share one ROS subscription per topic requested by browser streams."""

  def __init__(self, default_topic: str | None = None, *, auto_select: bool = False,
               max_previews: int = DEFAULT_MAX_PREVIEWS, preview_fps: int = DEFAULT_PREVIEW_FPS,
               labels: dict | None = None):
    self.instance_id = uuid.uuid4().hex
    self.default_topic = _validated_topic(default_topic) if default_topic is not None else ""
    self.auto_select = auto_select or not self.default_topic
    self.max_previews = _positive_int("max_previews", max_previews)
    self.preview_fps_limit = _positive_int("preview_fps", preview_fps)
    self.labels = labels or {}
    self._lock = threading.Lock()
    self._topics: list[str] = []
    self._known_topics: set[str] = set()
    self._frames: dict[str, LatestJpegFrame] = {}
    self._clients: dict[str, int] = {}
    self._client_ips: Counter[str] = Counter()
    self._connections: dict[socket.socket, tuple[str, str, str]] = {}
    self._previews: dict[tuple[str, str], socket.socket] = {}
    self._paused_ips: set[str] = set()
    self._sent_times: dict[socket.socket, deque[int]] = {}

  def discover(self, topics: list[str]) -> None:
    with self._lock:
      self._topics = sorted(set(topics))
      self._known_topics.update(topics)

  def discovery(self) -> dict:
    with self._lock:
      return {"topics": list(self._topics), "default_topic": self.default_topic,
        "auto_select": self.auto_select, "labels": self.labels}

  def initial_topic(self) -> str:
    with self._lock:
      return self.default_topic or (self._topics[0] if self._topics else "")

  def frames(self, topic: str) -> LatestJpegFrame | None:
    with self._lock:
      return self._frames.get(topic)

  def active(self) -> dict[str, LatestJpegFrame]:
    with self._lock:
      return dict(self._frames)

  def client_count(self, topic: str | None = None) -> int:
    with self._lock:
      return sum(self._clients.values()) if topic is None else self._clients.get(topic, 0)

  def viewers(self) -> dict:
    with self._lock:
      return {"preview_clients_total": sum(self._client_ips.values()),
        "preview_client_limit": self.max_previews,
        "preview_clients": [{"ip": ip, "count": count}
          for ip, count in sorted(self._client_ips.items())]}

  def paused(self, client_ip: str) -> bool:
    with self._lock:
      return client_ip in self._paused_ips

  def disconnect(self, client_ip: str) -> int:
    with self._lock:
      self._paused_ips.add(client_ip)
      connections = [connection for connection, (ip, _, _) in self._connections.items() if ip == client_ip]
    for connection in connections:
      try:
        connection.shutdown(socket.SHUT_RDWR)
      except OSError:
        pass
    return len(connections)

  def resume(self, client_ip: str) -> None:
    with self._lock:
      self._paused_ips.discard(client_ip)

  def open(self, topic: str, client_ip: str = "127.0.0.1",
           connection: socket.socket | None = None, preview_id: str = "") -> LatestJpegFrame:
    with self._lock:
      # A previously discovered camera may reconnect while a page is selecting it.
      if not topic or (topic != self.default_topic and topic not in self._known_topics):
        raise ValueError("select a discovered camera topic")
      if client_ip in self._paused_ips:
        raise PreviewPausedError("Preview disconnected; resume manually")
      frames = self._frames.get(topic)
      previous = self._previews.get((client_ip, preview_id)) if preview_id else None
      if previous is not None:
        # Transfer this page's slot before admitting its replacement. The old
        # handler may finish later; its close must not release the new slot.
        _, old_topic, _ = self._connections[previous]
        self._close(old_topic, client_ip, previous)
        try:
          previous.shutdown(socket.SHUT_RDWR)
        except OSError:
          pass
      if sum(self._clients.values()) >= self.max_previews:
        raise PreviewCapacityError("Camera preview slots are full")
      if topic not in self._frames:
        self._frames[topic] = frames if frames is not None else LatestJpegFrame()
      self._clients[topic] = self._clients.get(topic, 0) + 1
      self._client_ips[client_ip] += 1
      if connection is not None:
        self._connections[connection] = client_ip, topic, preview_id
        if preview_id:
          self._previews[client_ip, preview_id] = connection
          self._sent_times[connection] = deque(maxlen=2 * self.preview_fps_limit + 1)
      return self._frames[topic]

  def frame_sent(self, connection: socket.socket) -> None:
    with self._lock:
      times = self._sent_times.get(connection)
      if times is not None:
        times.append(time.monotonic_ns())

  def preview_fps(self, client_ip: str, preview_id: str, topic: str) -> float:
    """Measure this page's MJPEG delivery separately from ROS reception."""
    with self._lock:
      connection = self._previews.get((client_ip, preview_id))
      if connection is None or self._connections[connection][1] != topic:
        return 0.0
      times = self._sent_times[connection]
      cutoff = time.monotonic_ns() - _FPS_WINDOW_NS
      while times and times[0] < cutoff:
        times.popleft()
      if len(times) < 2 or times[-1] == times[0]:
        return 0.0
      return round((len(times) - 1) * 1e9 / (times[-1] - times[0]), 1)

  def close(self, topic: str, client_ip: str = "127.0.0.1",
            connection: socket.socket | None = None) -> None:
    with self._lock:
      self._close(topic, client_ip, connection)

  def _close(self, topic: str, client_ip: str, connection: socket.socket | None) -> None:
    if connection is not None:
      details = self._connections.pop(connection, None)
      if details is None:
        return  # Already replaced by the same browser page.
      if details[2]:
        self._previews.pop((client_ip, details[2]), None)
        self._sent_times.pop(connection, None)
    self._client_ips[client_ip] -= 1
    if self._client_ips[client_ip] == 0:
      del self._client_ips[client_ip]
    self._clients[topic] -= 1
    if self._clients[topic] == 0:
      del self._clients[topic]
      del self._frames[topic]


def create_ros_camera_receiver(streams: CameraStreams):
  from rclpy.node import Node
  from rclpy.qos import qos_profile_sensor_data
  from sensor_msgs.msg import CompressedImage

  class RosCameraReceiver(Node):
    def __init__(self) -> None:
      super().__init__("camera_web_viewer", namespace="/")
      self._camera_subscriptions = {}
      self._demand_timer = self.create_timer(0.5, self._update_subscription)

    def _receive(self, frames: LatestJpegFrame, message: CompressedImage) -> None:
      try:
        image_format = message.format.lower()
        if "jpeg" not in image_format and "jpg" not in image_format:
          raise ValueError("compressed image format is not JPEG")
        frames.update(message.data)
      except (TypeError, ValueError) as exc:
        self.get_logger().warning(f"dropping camera frame: {exc}")

    def _update_subscription(self) -> None:
      streams.discover([name for name, types in self.get_topic_names_and_types()
        if "sensor_msgs/msg/CompressedImage" in types and self.count_publishers(name) > 0])
      active = streams.active()
      for topic, (subscription, frames) in list(self._camera_subscriptions.items()):
        if active.get(topic) is not frames:
          self.destroy_subscription(subscription)
          del self._camera_subscriptions[topic]
          self.get_logger().info(f"camera subscription stopped: {topic}")
      for topic, frames in active.items():
        if topic not in self._camera_subscriptions:
          subscription = self.create_subscription(CompressedImage, topic,
            lambda message, frames=frames: self._receive(frames, message), qos_profile_sensor_data)
          self._camera_subscriptions[topic] = subscription, frames
          self.get_logger().info(f"camera subscription started: {topic}")

  return RosCameraReceiver()

class _CameraHttpServer(ThreadingHTTPServer):
  daemon_threads = True

  def __init__(self, address: tuple[str, int], streams: CameraStreams) -> None:
    self.streams = streams
    self.stopping = threading.Event()
    super().__init__(address, _CameraRequestHandler)

class _CameraRequestHandler(BaseHTTPRequestHandler):
  server: _CameraHttpServer

  def _viewer_ip(self) -> str:
    peer = ipaddress.ip_address(self.client_address[0])
    # Only the local Workbench proxy may supply the original viewer address.
    forwarded = self.headers.get("X-Sim2Real-Viewer-IP")
    if peer.is_loopback and forwarded:
      try:
        return str(ipaddress.ip_address(forwarded))
      except ValueError:
        pass
    return str(peer)

  def do_GET(self) -> None:
    request = urlsplit(self.path)
    query = parse_qs(request.query, keep_blank_values=True)
    topics = query.get("topic") or [self.server.streams.initial_topic()]
    if len(topics) != 1 or (not topics[0] and ("topic" in query or request.path == "/stream.mjpg")):
      self.send_error(400, "expected one camera topic")
      return
    topic = topics[0]
    if request.path == "/":
      self._send_bytes("text/html; charset=utf-8", _INDEX)
    elif request.path == "/topics.json":
      self._send_bytes("application/json", json.dumps(self.server.streams.discovery()).encode())
    elif request.path in ("/status.json", "/stream.mjpg"):
      preview_ids = query.get("preview_id", [""])
      if len(preview_ids) != 1 or len(preview_ids[0]) > 128:
        self.send_error(400, "expected one preview ID of at most 128 characters")
        return
      if request.path == "/status.json":
        self._send_status(topic, preview_ids[0])
      else:
        self._send_stream(topic, preview_ids[0])
    else:
      self.send_error(404)

  def do_POST(self) -> None:
    path = urlsplit(self.path).path
    if path not in ("/preview/disconnect", "/preview/resume"):
      self.send_error(404)
      return
    try:
      if self.headers.get_content_type() != "application/json":
        raise ValueError("expected JSON")
      size = int(self.headers.get("Content-Length", "0"))
      if not 0 < size <= 4096:
        raise ValueError("invalid body size")
      body = json.loads(self.rfile.read(size))
      if not isinstance(body, dict):
        raise ValueError("expected JSON object")
      if path == "/preview/disconnect":
        ip = str(ipaddress.ip_address(body.get("ip", "")))
        result = {"disconnected": self.server.streams.disconnect(ip)}
      else:
        self.server.streams.resume(self._viewer_ip())
        result = {"resumed": True}
    except (ValueError, TypeError) as exc:
      self.send_error(400, str(exc))
      return
    self._send_bytes("application/json", json.dumps(result).encode())

  def _send_bytes(self, content_type: str, payload: bytes) -> None:
    self.send_response(200)
    self.send_header("Content-Type", content_type)
    self.send_header("Content-Length", str(len(payload)))
    self.send_header("Cache-Control", "no-store")
    self.end_headers()
    self.wfile.write(payload)

  def _send_status(self, topic: str, preview_id: str) -> None:
    frames = self.server.streams.frames(topic)
    snapshot = frames.latest() if frames else None
    status = {
      "instance_id": self.server.streams.instance_id,
      "ready": snapshot is not None and 0 <= time.monotonic_ns() - snapshot.receive_timestamp_ns < _FPS_WINDOW_NS,
      "sequence": snapshot.sequence if snapshot else 0,
      "jpeg_bytes": len(snapshot.jpeg) if snapshot else 0,
      "interval_ms": frames.last_interval_ms() if frames else None,
      "fps": round(frames.receive_fps(), 2) if frames else 0.0,
      "preview_fps_limit": self.server.streams.preview_fps_limit,
      "preview_fps": self.server.streams.preview_fps(self._viewer_ip(), preview_id, topic),
      "stream_clients": self.server.streams.client_count(topic),
      "topic": topic,
      "viewer_ip": self._viewer_ip(),
      "preview_paused": self.server.streams.paused(self._viewer_ip()),
      **self.server.streams.viewers(),
    }
    payload = (json.dumps(status, separators=(",", ":")) + "\n").encode()
    self._send_bytes("application/json", payload)

  def _send_stream(self, topic: str, preview_id: str = "") -> None:
    client_ip = self._viewer_ip()
    try:
      frames = self.server.streams.open(topic, client_ip, self.connection, preview_id)
    except PreviewPausedError as exc:
      self.send_error(403, str(exc))
      return
    except PreviewCapacityError as exc:
      self.send_error(429, str(exc))
      return
    except ValueError as exc:
      self.send_error(400, str(exc))
      return
    try:
      # Bound queued video and release clients that stop consuming it.
      self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 * 1024)
      self.connection.settimeout(_STREAM_WRITE_TIMEOUT_S)
      self.send_response(200)
      self.send_header(
        "Content-Type",
        "multipart/x-mixed-replace; boundary=frame",
      )
      self.send_header("Cache-Control", "no-store")
      self.end_headers()
      sequence = 0
      next_send = 0.0
      while not self.server.stopping.is_set() and not self.server.streams.paused(client_ip):
        # Wait before selecting the latest JPEG; skip old frames without
        # decoding, re-encoding, or building a queue for slower clients.
        if self.server.stopping.wait(max(0.0, next_send - time.monotonic())):
          return
        snapshot = frames.wait_after(sequence, timeout_s=1.0)
        if snapshot is None:
          readable, _, _ = select.select([self.connection], [], [], 0.0)
          if readable and not self.connection.recv(1, socket.MSG_PEEK):
            return
          continue
        sequence = snapshot.sequence
        next_send = time.monotonic() + 1.0 / self.server.streams.preview_fps_limit
        self.wfile.write(b"--" + _BOUNDARY + b"\r\n")
        self.wfile.write(b"Content-Type: image/jpeg\r\n")
        self.wfile.write(
          f"Content-Length: {len(snapshot.jpeg)}\r\n\r\n".encode()
        )
        self.wfile.write(snapshot.jpeg)
        self.wfile.write(b"\r\n")
        self.wfile.flush()
        if preview_id:
          self.server.streams.frame_sent(self.connection)
    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
      pass
    finally:
      self.server.streams.close(topic, client_ip, self.connection)

  def log_message(self, format: str, *args: object) -> None:
    del format, args


class CameraWebServer:
  def __init__(
    self,
    streams: CameraStreams,
    host: str = DEFAULT_HTTP_HOST,
    port: int = DEFAULT_HTTP_PORT,
  ) -> None:
    if not isinstance(host, str) or not host:
      raise ValueError("HTTP host must be a non-empty string")
    if (
      not isinstance(port, int)
      or isinstance(port, bool)
      or not 0 <= port <= 65535
    ):
      raise ValueError("HTTP port must be an integer in [0, 65535]")
    # Workbench uses a fixed verified port; do not silently choose another.
    if port == 0:
      self._server = _CameraHttpServer((host, 0), streams)
    else:
      self._server = self._bind_first_free(host, port, streams)
    self._thread: threading.Thread | None = None
    self._closed = False

  @staticmethod
  def _bind_first_free(
    host: str,
    port: int,
    streams: CameraStreams,
  ) -> _CameraHttpServer:
    last = min(port + _PORT_SEARCH_LIMIT - 1, 65535)
    for candidate in range(port, last + 1):
      try:
        return _CameraHttpServer((host, candidate), streams)
      except OSError as exc:
        if exc.errno != errno.EADDRINUSE:
          raise
    raise OSError(
      errno.EADDRINUSE,
      f"no free HTTP port in [{port}, {last}]",
    )

  @property
  def address(self) -> tuple[str, int]:
    host, port = self._server.server_address[:2]
    return str(host), int(port)

  @property
  def stream_client_count(self) -> int:
    return self._server.streams.client_count()

  def start(self) -> None:
    if self._closed:
      raise RuntimeError("camera web server is closed")
    if self._thread is not None:
      return
    self._thread = threading.Thread(
      target=self._server.serve_forever,
      name="camera-web-viewer",
      daemon=True,
    )
    self._thread.start()

  def close(self) -> None:
    if self._closed:
      return
    self._closed = True
    self._server.stopping.set()
    if self._thread is not None:
      self._server.shutdown()
      self._thread.join(timeout=2.0)
    self._server.server_close()


def parse_args(
  argv: list[str] | None,
) -> tuple[argparse.Namespace, list[str]]:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument(
    "--topic",
    default=None,
    help=(
      "initial compressed image topic; the web page can switch topics. "
      "Relative names resolve under ROS_NAMESPACE, "
      "absolute names select it exactly; omitted selects a discovered camera"
    ),
  )
  parser.add_argument("--robot", help="robot ID for preview settings")
  parser.add_argument("--config", type=Path, help="preview settings YAML")
  parser.add_argument("--target", default="robot", help="preferred topic selection key")
  parser.add_argument("--host", default=DEFAULT_HTTP_HOST)
  parser.add_argument(
    "--port",
    type=int,
    default=DEFAULT_HTTP_PORT,
    help=(
      "HTTP port; a busy port fails rather than choosing another "
      "one, 0 lets the OS choose (default: %(default)s)"
    ),
  )
  return parser.parse_known_args(argv)


def main(args: list[str] | None = None) -> None:
  options, ros_args = parse_args(args)

  import rclpy
  from rclpy.executors import ExternalShutdownException

  settings = load_viewer_config(options.config, options.target, options.robot)
  if options.topic:
    settings["default_topic"] = options.topic
  streams = CameraStreams(auto_select=options.topic is None, **settings)
  rclpy.init(args=ros_args)
  node = create_ros_camera_receiver(streams)
  if streams.default_topic:
    streams.default_topic = node.resolve_topic_name(streams.default_topic)
  server = CameraWebServer(streams, host=options.host, port=options.port)
  server.start()
  host, port = server.address
  selection = f"Initial topic: {streams.default_topic}" if options.topic else "Camera topics: automatic discovery"
  print(
    "\nCamera viewer\n"
    f"\n  http://{host}:{port}/\n"
    f"\n{selection}\n",
    flush=True,
  )
  try:
    rclpy.spin(node)
  except (KeyboardInterrupt, ExternalShutdownException):
    pass
  finally:
    server.close()
    node.destroy_node()
    if rclpy.ok():
      rclpy.shutdown()


if __name__ == "__main__":
  main()

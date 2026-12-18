"""ROS 2 subscriber for the Isaac Sim depth images (``<ns>/<camera>/depth``, 32FC1 metres).

The sim publishes them only when started with ``omnitec_stack_env.py --depth``. This runs its own
node and executor thread beside GPT-Gear-IsaacSim's ``RosEnvClient``, which knows no depth topics.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Mapping

import numpy as np


def decode_depth(encoding: str, height: int, width: int, step: int, data: bytes) -> np.ndarray | None:
    """sensor_msgs/Image depth payload -> float32 (h, w) metres; None for unsupported encodings."""
    if encoding == "32FC1":
        row = np.frombuffer(data, np.float32).reshape(height, step // 4)
    elif encoding == "16UC1":
        row = np.frombuffer(data, np.uint16).reshape(height, step // 2).astype(np.float32) / 1000.0
    else:
        return None
    return np.ascontiguousarray(row[:, :width], dtype=np.float32)


class RosDepthClient:
    def __init__(
        self, namespace: str, topics: Mapping[str, str], node_name: str = "omni_gear_isaacsim_depth"
    ):
        """topics: camera name -> depth topic (absolute)."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        if not rclpy.ok():
            rclpy.init()
        self.topics = dict(topics)
        self.node = rclpy.create_node(node_name, namespace=namespace)
        self._lock = threading.Lock()
        self._depth: dict[str, tuple[np.ndarray, float]] = {}
        for cam, topic in self.topics.items():
            self.node.create_subscription(
                Image, topic, lambda m, c=cam: self._on_depth(c, m), qos_profile_sensor_data
            )
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        while not self._stop.is_set():
            self._executor.spin_once(timeout_sec=0.05)

    def _on_depth(self, cam: str, m) -> None:
        depth = decode_depth(m.encoding, m.height, m.width, m.step, bytes(m.data))
        if depth is None:
            return
        with self._lock:
            self._depth[cam] = (depth, time.monotonic())

    def fresh(self, after: float, cameras: list[str], timeout: float = 30.0) -> dict[str, np.ndarray]:
        """One depth image per camera received after monotonic time ``after``."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                got = {c: self._depth[c] for c in cameras if c in self._depth}
            if len(got) == len(cameras) and all(t > after for _, t in got.values()):
                return {c: d for c, (d, _) in got.items()}
            time.sleep(0.01)
        missing = sorted(set(cameras) - set(got))
        raise TimeoutError(
            f"no fresh depth images for {missing or cameras}; start the sim with "
            "scripts/omnitec_stack_env.py --depth"
        )

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
        self._executor.shutdown()
        self.node.destroy_node()

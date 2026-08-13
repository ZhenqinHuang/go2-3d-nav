"""Minimal ROS 2 I/O used by the guarded motion smoke test."""

from __future__ import annotations

from copy import deepcopy
import json
import threading


try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
except ImportError:
    rclpy = None


class RclpySmokeTestAdapter:
    """Expose only gateway status, SCAN authorization, and manual velocity."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError("ROS 2 rclpy is required for the smoke test")
        self._owns_context = not rclpy.ok()
        if self._owns_context:
            rclpy.init()

        self._lock = threading.RLock()
        self._state = {
            "gateway_link": "offline",
            "last_ack_age_sec": None,
            "navigation_authorized": False,
        }
        self._node = Node("go2_motion_smoke_test_adapter")
        self._manual_publisher = self._node.create_publisher(
            Twist, "/go2/manual_cmd_vel", 10
        )
        self._subscriptions = [self._node.create_subscription(
            String,
            "/go2_cmd_vel_gateway/status",
            self._gateway_status_callback,
            10,
        )]
        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(
            target=self._executor.spin,
            name="go2-motion-smoke-test-ros",
            daemon=True,
        )
        self._spin_thread.start()
        self._closed = False

    def get_state(self) -> dict:
        with self._lock:
            return deepcopy(self._state)

    def manual_command(self, vx: float, vy: float, vyaw: float) -> None:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(vyaw)
        self._manual_publisher.publish(message)

    def close(self) -> None:
        if self._closed:
            return
        try:
            self.manual_command(0.0, 0.0, 0.0)
        finally:
            self._executor.shutdown(timeout_sec=1.0)
            self._spin_thread.join(timeout=1.0)
            self._node.destroy_node()
            if self._owns_context and rclpy.ok():
                rclpy.shutdown()
            self._closed = True

    def _gateway_status_callback(self, message) -> None:
        try:
            status = json.loads(message.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        with self._lock:
            if status.get("gateway_link") in {"online", "offline"}:
                self._state["gateway_link"] = status["gateway_link"]
            ack_age = status.get("last_ack_age_sec")
            if ack_age is None or isinstance(ack_age, (int, float)):
                self._state["last_ack_age_sec"] = ack_age
            authorized = status.get("navigation_authorized")
            if isinstance(authorized, bool):
                self._state["navigation_authorized"] = authorized

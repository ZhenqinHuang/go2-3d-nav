"""Narrow ROS 2 adapter used by the authenticated console backend.

The browser never supplies topic or service names.  Only the fixed operations
defined here are reachable through the HTTP API.
"""

from __future__ import annotations

from copy import deepcopy
import json
import math
import re
import threading
import time

try:
    import rclpy
    from geometry_msgs.msg import (
        PoseStamped,
        PoseWithCovarianceStamped,
        Twist,
    )
    from nav_msgs.msg import Odometry, Path
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from scan_planner_msgs.msg import Bspline
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger
    from unitree_go.msg import LowState, SportModeState
except ImportError:
    rclpy = None

GATEWAY_STATUS_TIMEOUT_SEC = 1.0
TF_STATUS_TIMEOUT_SEC = 1.0
GOAL_ID_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,95}\Z")
BUNDLE_SHA_PATTERN = re.compile(r"[0-9a-fA-F]{64}\Z")


def _with_gateway_freshness(
    state: dict,
    *,
    status_at: float | None,
    now: float,
    timeout_sec: float = GATEWAY_STATUS_TIMEOUT_SEC,
) -> dict:
    result = deepcopy(state)
    if status_at is None or now - status_at > timeout_sec:
        result.update(
            {
                "gateway_link": "offline",
                "control_ready": False,
                "block_reason": "gateway_status_stale",
            }
        )
    return result


def _valid_path_binding(goal_id, points, bundle_sha) -> bool:
    if (
        not isinstance(goal_id, str)
        or GOAL_ID_PATTERN.fullmatch(goal_id) is None
        or not isinstance(bundle_sha, str)
        or BUNDLE_SHA_PATTERN.fullmatch(bundle_sha) is None
        or not isinstance(points, (list, tuple))
        or len(points) < 2
    ):
        return False
    return all(
        isinstance(point, (list, tuple))
        and len(point) == 3
        and all(
            isinstance(value, (int, float))
            and not isinstance(value, bool)
            and math.isfinite(value)
            for value in point
        )
        for point in points
    )


class DemoRosAdapter:
    """Motion-free adapter for local UI checks and operator training."""

    def __init__(self, *, nav2_status: str = "IDLE") -> None:
        self._lock = threading.RLock()
        self._state = {
            "battery_percent": 78,
            "control_ready": True,
            "gateway_link": "online",
            "last_ack_age_sec": 0.0,
            "motion_mode": "demo",
            "localization_ready": True,
            "active_source": "idle",
            "estop_latched": False,
            "posture": "unknown",
            "command_pending": False,
            "block_reason": None,
            "velocity": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0},
            "odometry": {"x": 1.24, "y": -0.38, "yaw": 0.12},
            "scan_frozen": True,
            "scan_healthy": True,
            "navigation_authorized": False,
        }
        self._published_goal_id = None
        self._published_bundle_sha = None
        self.published_path = None

    def get_state(self) -> dict:
        with self._lock:
            return deepcopy(self._state)

    def set_posture(self, posture: str) -> bool:
        if posture not in {"stand", "lie"}:
            return False
        with self._lock:
            value = "standing" if posture == "stand" else "lying"
            self._state["motion_mode"] = value
            self._state["posture"] = value
        return True

    def emergency_stop(self) -> bool:
        self.manual_command(0.0, 0.0, 0.0)
        with self._lock:
            self._state["estop_latched"] = True
            self._state["control_ready"] = False
            self._state["block_reason"] = "estop_latched"
        return True

    def reset_emergency_stop(self) -> bool:
        with self._lock:
            self._state["estop_latched"] = False
            self._state["control_ready"] = True
            self._state["block_reason"] = None
        return True

    def manual_command(self, vx: float, vy: float, vyaw: float) -> bool:
        with self._lock:
            self._state["velocity"] = {
                "vx": float(vx),
                "vy": float(vy),
                "vyaw": float(vyaw),
            }
        return True

    def cancel_navigation(self) -> bool:
        with self._lock:
            self._state["scan_frozen"] = True
            self._state["navigation_authorized"] = False
        return True

    def publish_pct_path(self, goal_id: str, points, bundle_sha: str) -> bool:
        if not _valid_path_binding(goal_id, points, bundle_sha):
            return False
        with self._lock:
            self._published_goal_id = goal_id
            self._published_bundle_sha = bundle_sha.lower()
            self.published_path = deepcopy(points)
        return True

    def set_scan_frozen(self, frozen: bool) -> bool:
        with self._lock:
            if not frozen and not self._state["navigation_authorized"]:
                return False
            self._state["scan_frozen"] = bool(frozen)
            if frozen:
                self._state["navigation_authorized"] = False
        return True

    def authorize_navigation(self, goal_id: str, bundle_sha: str) -> bool:
        with self._lock:
            accepted = (goal_id, bundle_sha.lower()) == (
                self._published_goal_id,
                self._published_bundle_sha,
            )
            self._state["navigation_authorized"] = accepted
            return accepted

    def heartbeat_navigation(self, goal_id: str, bundle_sha: str) -> bool:
        with self._lock:
            return self._state["navigation_authorized"] and (
                goal_id,
                bundle_sha.lower(),
            ) == (self._published_goal_id, self._published_bundle_sha)

    def revoke_navigation(self) -> None:
        with self._lock:
            self._state["navigation_authorized"] = False

    def set_initial_pose(self, x: float, y: float, yaw: float) -> bool:
        with self._lock:
            self._state["odometry"] = {"x": x, "y": y, "yaw": yaw}
        return True

    def localization_marker(self):
        return None

    def wait_for_localization_update(self, marker, timeout_sec: float) -> bool:
        return True

    def close(self) -> None:
        self.set_scan_frozen(True)
        self.manual_command(0.0, 0.0, 0.0)


class RclpyRosAdapter:
    """Owns a small ROS node and exposes fixed synchronous operations."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError("ROS 2 and unitree_go messages are required")
        self._owns_context = not rclpy.ok()
        if self._owns_context:
            rclpy.init()

        self._lock = threading.RLock()
        self._state = {
            "battery_percent": None,
            "control_ready": False,
            "gateway_link": "offline",
            "last_ack_age_sec": None,
            "motion_mode": "unknown",
            "localization_ready": False,
            "active_source": "idle",
            "estop_latched": False,
            "posture": "unknown",
            "command_pending": False,
            "block_reason": "gateway_status_missing",
            "velocity": {"vx": 0.0, "vy": 0.0, "vyaw": 0.0},
            "odometry": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "scan_frozen": True,
            "scan_healthy": False,
            "bspline_fresh": False,
            "navigation_authorized": False,
            "nav_publisher_count": 0,
        }
        self._node = Node("go2_console_ros_adapter")
        self._gateway_status_at = None
        self._map_to_odom_at = None
        self._scan_status_at = None
        self._bspline_at = None
        self._published_goal_id = None
        self._published_bundle_sha = None
        self._navigation_authorized = False
        self._scan_frozen = True
        best_effort = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT
        )
        reliable_one = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        freeze_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._manual_publisher = self._node.create_publisher(
            Twist, "/go2/manual_cmd_vel", 10
        )
        self._pct_path_publisher = self._node.create_publisher(
            Path, "/go2_3d_nav/initial_path", reliable_one
        )
        self._freeze_publisher = self._node.create_publisher(
            Bool, "/go2_3d_nav/execution_frozen", freeze_qos
        )
        self._navigation_authorization_publisher = self._node.create_publisher(
            String, "/go2_3d_nav/navigation_authorization", reliable_one
        )
        self._emergency_stop_client = self._node.create_client(
            Trigger, "/go2_cmd_vel_gateway/emergency_stop"
        )
        self._reset_emergency_stop_client = self._node.create_client(
            Trigger, "/go2_cmd_vel_gateway/reset_emergency_stop"
        )
        self._stand_up_client = self._node.create_client(
            Trigger, "/go2_cmd_vel_gateway/stand_up"
        )
        self._stand_down_client = self._node.create_client(
            Trigger, "/go2_cmd_vel_gateway/stand_down"
        )
        self._initial_pose_publisher = self._node.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self._subscriptions = [
            self._node.create_subscription(
                String,
                "/go2_cmd_vel_gateway/status",
                self._gateway_status_callback,
                10,
            ),
            self._node.create_subscription(
                Odometry, "/odom", self._odometry_callback, 10
            ),
            self._node.create_subscription(
                Odometry,
                "/map_to_odom",
                self._map_to_odom_callback,
                reliable_one,
            ),
            self._node.create_subscription(
                Bspline,
                "/go2_3d_nav/planning/bspline",
                self._bspline_callback,
                10,
            ),
            self._node.create_subscription(
                Bool,
                "/go2_3d_nav/execution_frozen",
                self._freeze_callback,
                freeze_qos,
            ),
            self._node.create_subscription(
                LowState, "/lowstate", self._low_state_callback, best_effort
            ),
            self._node.create_subscription(
                SportModeState,
                "/sportmodestate",
                self._sport_state_callback,
                best_effort,
            ),
        ]

        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(
            target=self._executor.spin,
            name="go2-console-ros",
            daemon=True,
        )
        self._spin_thread.start()
        self._closed = False
        self.set_scan_frozen(True)

    def get_state(self) -> dict:
        with self._lock:
            now = time.monotonic()
            state = deepcopy(self._state)
            state["tf_ready"] = bool(
                self._map_to_odom_at is not None
                and now - self._map_to_odom_at <= TF_STATUS_TIMEOUT_SEC
            )
            state["scan_healthy"] = bool(
                self._scan_status_at is not None
                and now - self._scan_status_at <= GATEWAY_STATUS_TIMEOUT_SEC
            )
            state["bspline_fresh"] = bool(
                self._bspline_at is not None
                and now - self._bspline_at <= GATEWAY_STATUS_TIMEOUT_SEC
            )
            state["scan_frozen"] = self._scan_frozen
            state["navigation_authorized"] = self._navigation_authorized
            return _with_gateway_freshness(
                state,
                status_at=self._gateway_status_at,
                now=now,
            )

    def set_posture(self, posture: str) -> bool:
        client = {
            "stand": self._stand_up_client,
            "lie": self._stand_down_client,
        }.get(posture)
        if client is None:
            return False
        response = self._call_service(
            client, Trigger.Request(), timeout_sec=1.0
        )
        return bool(response and response.success)

    def emergency_stop(self) -> bool:
        self.manual_command(0.0, 0.0, 0.0)
        response = self._call_service(
            self._emergency_stop_client, Trigger.Request(), timeout_sec=1.0
        )
        return bool(response and response.success)

    def reset_emergency_stop(self) -> bool:
        response = self._call_service(
            self._reset_emergency_stop_client,
            Trigger.Request(),
            timeout_sec=1.0,
        )
        return bool(response and response.success)

    def manual_command(self, vx: float, vy: float, vyaw: float) -> bool:
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(vyaw)
        self._manual_publisher.publish(message)
        return True

    def cancel_navigation(self) -> bool:
        self.set_scan_frozen(True)
        with self._lock:
            self._published_goal_id = None
            self._published_bundle_sha = None
        return True

    def publish_pct_path(self, goal_id: str, points, bundle_sha: str) -> bool:
        now = time.monotonic()
        with self._lock:
            tf_ready = bool(
                self._state.get("localization_ready") is True
                and self._map_to_odom_at is not None
                and now - self._map_to_odom_at <= TF_STATUS_TIMEOUT_SEC
            )
        if not tf_ready or not _valid_path_binding(goal_id, points, bundle_sha):
            return False
        stamp = self._node.get_clock().now().to_msg()
        message = Path()
        message.header.frame_id = "map"
        message.header.stamp = stamp
        for x, y, z in points:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = stamp
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = float(z)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self._pct_path_publisher.publish(message)
        with self._lock:
            self._published_goal_id = goal_id
            self._published_bundle_sha = bundle_sha.lower()
        return True

    def set_scan_frozen(self, frozen: bool) -> bool:
        frozen = bool(frozen)
        with self._lock:
            if not frozen and not self._navigation_authorized:
                return False
        message = Bool()
        message.data = frozen
        self._freeze_publisher.publish(message)
        with self._lock:
            self._scan_frozen = frozen
            self._state["scan_frozen"] = frozen
        if frozen:
            self.revoke_navigation()
        return True

    def authorize_navigation(
        self, goal_id: str, bundle_sha: str, *, ttl_sec: float = 0.5
    ) -> bool:
        with self._lock:
            if (goal_id, str(bundle_sha).lower()) != (
                self._published_goal_id,
                self._published_bundle_sha,
            ):
                return False
        return self._publish_authorization(
            "authorize", goal_id, bundle_sha, ttl_sec=ttl_sec
        )

    def heartbeat_navigation(
        self, goal_id: str, bundle_sha: str, *, ttl_sec: float = 0.5
    ) -> bool:
        with self._lock:
            if not self._navigation_authorized or (
                goal_id,
                str(bundle_sha).lower(),
            ) != (self._published_goal_id, self._published_bundle_sha):
                return False
        return self._publish_authorization(
            "heartbeat", goal_id, bundle_sha, ttl_sec=ttl_sec
        )

    def revoke_navigation(self) -> None:
        message = String()
        message.data = json.dumps({"action": "revoke"}, separators=(",", ":"))
        self._navigation_authorization_publisher.publish(message)
        with self._lock:
            self._navigation_authorized = False
            self._state["navigation_authorized"] = False

    def _publish_authorization(
        self, action: str, goal_id: str, bundle_sha: str, *, ttl_sec: float
    ) -> bool:
        if (
            action not in {"authorize", "heartbeat"}
            or not isinstance(goal_id, str)
            or GOAL_ID_PATTERN.fullmatch(goal_id) is None
            or not isinstance(bundle_sha, str)
            or BUNDLE_SHA_PATTERN.fullmatch(bundle_sha) is None
            or not isinstance(ttl_sec, (int, float))
            or isinstance(ttl_sec, bool)
            or not math.isfinite(ttl_sec)
            or not 0.0 < ttl_sec <= 1.0
        ):
            return False
        message = String()
        message.data = json.dumps(
            {
                "action": action,
                "goal_id": goal_id,
                "bundle_sha": bundle_sha.lower(),
                "ttl_sec": float(ttl_sec),
            },
            separators=(",", ":"),
        )
        self._navigation_authorization_publisher.publish(message)
        with self._lock:
            self._navigation_authorized = True
            self._state["navigation_authorized"] = True
        return True

    def set_initial_pose(self, x: float, y: float, yaw: float) -> bool:
        message = PoseWithCovarianceStamped()
        message.header.frame_id = "map"
        message.header.stamp = self._node.get_clock().now().to_msg()
        pose = self._pose_stamped(x, y, yaw).pose
        message.pose.pose = pose
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.06853891945200942
        self._initial_pose_publisher.publish(message)
        return True

    def localization_marker(self):
        with self._lock:
            return self._gateway_status_at

    def wait_for_localization_update(self, marker, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self._lock:
                if (
                    self._gateway_status_at is not None
                    and self._gateway_status_at != marker
                    and self._state.get("localization_ready") is True
                ):
                    return True
            time.sleep(0.02)
        return False

    def close(self) -> None:
        if self._closed:
            return
        try:
            self.set_scan_frozen(True)
            self.manual_command(0.0, 0.0, 0.0)
        finally:
            self._executor.shutdown(timeout_sec=1.0)
            self._spin_thread.join(timeout=1.0)
            self._node.destroy_node()
            if self._owns_context and rclpy.ok():
                rclpy.shutdown()
            self._closed = True

    def _call_service(self, client, request, *, timeout_sec: float):
        if not client.wait_for_service(timeout_sec=min(0.5, timeout_sec)):
            return None
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            return None
        try:
            return future.result()
        except Exception:
            return None

    def _pose_stamped(self, x: float, y: float, yaw: float):
        import math

        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.pose.position.x = float(x)
        message.pose.position.y = float(y)
        message.pose.orientation.z = math.sin(float(yaw) / 2.0)
        message.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return message

    def _gateway_status_callback(self, message) -> None:
        try:
            status = json.loads(message.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            return
        with self._lock:
            for name in (
                "control_ready",
                "localization_ready",
                "estop_latched",
                "command_pending",
            ):
                if isinstance(status.get(name), bool):
                    self._state[name] = status[name]
            for name in (
                "gateway_link",
                "active_source",
                "block_reason",
            ):
                value = status.get(name)
                if value is None or isinstance(value, str):
                    self._state[name] = value
            ack_age = status.get("last_ack_age_sec")
            if ack_age is None or isinstance(ack_age, (int, float)):
                self._state["last_ack_age_sec"] = ack_age
            publisher_count = status.get("nav_publisher_count")
            if type(publisher_count) is int and publisher_count >= 0:
                self._state["nav_publisher_count"] = publisher_count
            posture = status.get("posture")
            if isinstance(posture, str):
                self._state["posture"] = posture
                self._state["motion_mode"] = posture
            battery_soc = status.get("battery_soc")
            if isinstance(battery_soc, (int, float)) and 0 <= battery_soc <= 100:
                self._state["battery_percent"] = int(battery_soc)
            self._gateway_status_at = time.monotonic()

    def _odometry_callback(self, message) -> None:
        pose = message.pose.pose
        orientation = pose.orientation
        import math

        yaw = math.atan2(
            2.0
            * (
                orientation.w * orientation.z
                + orientation.x * orientation.y
            ),
            1.0
            - 2.0
            * (
                orientation.y * orientation.y
                + orientation.z * orientation.z
            ),
        )
        with self._lock:
            self._state["odometry"] = {
                "x": float(pose.position.x),
                "y": float(pose.position.y),
                "z": float(pose.position.z),
                "yaw": yaw,
            }
            self._state["velocity"] = {
                "vx": float(message.twist.twist.linear.x),
                "vy": float(message.twist.twist.linear.y),
                "vyaw": float(message.twist.twist.angular.z),
            }

    def _map_to_odom_callback(self, _message) -> None:
        with self._lock:
            self._map_to_odom_at = time.monotonic()

    def _bspline_callback(self, _message) -> None:
        with self._lock:
            self._bspline_at = time.monotonic()

    def _freeze_callback(self, message) -> None:
        with self._lock:
            self._scan_status_at = time.monotonic()
            self._scan_frozen = bool(message.data)
            self._state["scan_frozen"] = self._scan_frozen

    def _low_state_callback(self, message) -> None:
        battery = None
        bms_state = getattr(message, "bms_state", None)
        if bms_state is not None:
            battery = getattr(bms_state, "soc", None)
        if battery is None:
            battery = getattr(message, "soc", None)
        if battery is not None:
            with self._lock:
                self._state["battery_percent"] = int(battery)

    def _sport_state_callback(self, message) -> None:
        mode = getattr(message, "mode", "unknown")
        velocity = getattr(message, "velocity", None)
        yaw_speed = getattr(message, "yaw_speed", 0.0)
        with self._lock:
            self._state["motion_mode"] = str(mode)
            if velocity is not None and len(velocity) >= 2:
                self._state["velocity"] = {
                    "vx": float(velocity[0]),
                    "vy": float(velocity[1]),
                    "vyaw": float(yaw_speed),
                }

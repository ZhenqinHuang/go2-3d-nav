#!/usr/bin/env python3
"""Optional cloud bridge for read-only odometry telemetry and TTS text."""

import asyncio
import json
import queue
import threading

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

try:
    import websockets
except ImportError as exc:
    raise RuntimeError("websockets is required for the optional cloud bridge") from exc


PING_INTERVAL = 30.0


class WebBridgeNode(Node):
    """Upload odometry and accept only non-motion TTS messages."""

    def __init__(self):
        super().__init__("web_bridge_node")
        self.declare_parameter("server_url", "")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("localization_topic", "/localization")
        self.declare_parameter("odom_publish_hz", 2.0)
        self.declare_parameter("nav_status_publish_hz", 1.0)
        self.declare_parameter("reconnect_delay_sec", 5.0)

        self.server_url = str(self.get_parameter("server_url").value)
        self.odom_hz = float(self.get_parameter("odom_publish_hz").value)
        self.localization_hz = float(
            self.get_parameter("nav_status_publish_hz").value
        )
        self.reconnect_delay = float(
            self.get_parameter("reconnect_delay_sec").value
        )
        self._lock = threading.Lock()
        self._odom_msg = None
        self._localization_msg = None
        self._send_queue = queue.Queue(maxsize=60)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter("odom_topic").value,
            self._odom_callback,
            qos,
        )
        self.create_subscription(
            Odometry,
            self.get_parameter("localization_topic").value,
            self._localization_callback,
            qos,
        )
        self._tts_publisher = self.create_publisher(String, "/tts_text", 10)
        self.create_timer(1.0 / self.odom_hz, self._send_odom)
        self.create_timer(1.0 / self.localization_hz, self._send_localization)

        if self.server_url:
            threading.Thread(target=self._websocket_thread, daemon=True).start()
            self.get_logger().info("optional read-only telemetry bridge enabled")
        else:
            self.get_logger().warning("server_url is empty; cloud bridge is disabled")

    def _odom_callback(self, message):
        with self._lock:
            self._odom_msg = message

    def _localization_callback(self, message):
        with self._lock:
            self._localization_msg = message

    def _send_odom(self):
        with self._lock:
            message = self._odom_msg
        if message is not None:
            self._enqueue("/odom", message)

    def _send_localization(self):
        with self._lock:
            message = self._localization_msg
        if message is not None:
            self._enqueue("/localization", message)

    def _enqueue(self, topic, message):
        payload = json.dumps(
            {
                "action": "broadcast",
                "message": {
                    "op": "publish",
                    "topic": topic,
                    "type": "nav_msgs/msg/Odometry",
                    "msg": self._odometry_payload(message),
                },
            }
        )
        try:
            self._send_queue.put_nowait(payload)
        except queue.Full:
            try:
                self._send_queue.get_nowait()
                self._send_queue.put_nowait(payload)
            except queue.Empty:
                pass

    @staticmethod
    def _odometry_payload(message):
        pose = message.pose.pose
        twist = message.twist.twist
        return {
            "header": {
                "stamp": {
                    "sec": message.header.stamp.sec,
                    "nanosec": message.header.stamp.nanosec,
                },
                "frame_id": message.header.frame_id,
            },
            "child_frame_id": message.child_frame_id,
            "pose": {
                "pose": {
                    "position": {
                        "x": pose.position.x,
                        "y": pose.position.y,
                        "z": pose.position.z,
                    },
                    "orientation": {
                        "x": pose.orientation.x,
                        "y": pose.orientation.y,
                        "z": pose.orientation.z,
                        "w": pose.orientation.w,
                    },
                },
                "covariance": list(message.pose.covariance),
            },
            "twist": {
                "twist": {
                    "linear": {
                        "x": twist.linear.x,
                        "y": twist.linear.y,
                        "z": twist.linear.z,
                    },
                    "angular": {
                        "x": twist.angular.x,
                        "y": twist.angular.y,
                        "z": twist.angular.z,
                    },
                },
                "covariance": list(message.twist.covariance),
            },
        }

    def _handle_server_message(self, raw):
        try:
            data = json.loads(raw)
        except (TypeError, json.JSONDecodeError):
            return
        if data.get("type") == "miniprogram_push":
            data = data.get("message", {})
        message = data.get("message", data)
        if message.get("topic") != "/tts_text":
            return
        text = message.get("msg", {}).get("data", "")
        if isinstance(text, str) and text:
            output = String()
            output.data = text
            self._tts_publisher.publish(output)

    def _websocket_thread(self):
        asyncio.run(self._websocket_main())

    async def _websocket_main(self):
        while rclpy.ok():
            try:
                async with websockets.connect(
                    self.server_url, ping_interval=None, close_timeout=5
                ) as socket:
                    await asyncio.gather(
                        self._sender(socket),
                        self._receiver(socket),
                        self._keepalive(socket),
                    )
            except Exception as exc:
                self.get_logger().warning(f"cloud bridge disconnected: {exc}")
            await asyncio.sleep(self.reconnect_delay)

    async def _sender(self, socket):
        loop = asyncio.get_running_loop()
        while True:
            await socket.send(
                await loop.run_in_executor(None, self._send_queue.get)
            )

    async def _receiver(self, socket):
        loop = asyncio.get_running_loop()
        async for message in socket:
            await loop.run_in_executor(None, self._handle_server_message, message)

    @staticmethod
    async def _keepalive(socket):
        while True:
            await asyncio.sleep(PING_INTERVAL)
            await socket.send(json.dumps({"action": "ping"}))


def main(args=None):
    rclpy.init(args=args)
    node = WebBridgeNode()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

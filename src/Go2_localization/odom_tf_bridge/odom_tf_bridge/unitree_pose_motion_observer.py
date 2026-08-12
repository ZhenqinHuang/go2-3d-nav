#!/usr/bin/env python3
"""Subscriber-only evidence recorder for manual calibration segments."""

import argparse
import json
import math
import os
import tempfile
import time
from pathlib import Path


def atomic_write_json(output, value):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=output.parent,
                                         prefix="." + output.name + ".", suffix=".tmp", delete=False) as handle:
            temporary = Path(handle.name)
            os.chmod(temporary, 0o600)
            json.dump(value, handle, sort_keys=True, allow_nan=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, output)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def capture_with_atomic_result(capture, snapshot, output):
    interrupted = False
    try:
        interrupted = bool(capture())
    except KeyboardInterrupt:
        interrupted = True
    finally:
        atomic_write_json(output, snapshot(interrupted))
    return 130 if interrupted else 0


def run(duration, output):
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    try:
        from unitree_api.msg import Request
    except ImportError:
        Request = None

    class Observer(Node):
        def __init__(self):
            super().__init__("unitree_pose_manual_observer")
            self.started = time.monotonic_ns()
            self.events, self.control_events = [], []
            reliable = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                                  durability=QoSDurabilityPolicy.VOLATILE,
                                  history=QoSHistoryPolicy.KEEP_LAST, depth=100)
            best_effort = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                     durability=QoSDurabilityPolicy.VOLATILE,
                                     history=QoSHistoryPolicy.KEEP_LAST, depth=100)
            self.create_subscription(PoseStamped, "/utlidar/robot_pose",
                                     lambda msg: self.pose("input", msg.header, msg.pose), reliable)
            self.create_subscription(Odometry, "/unitree/odom",
                                     lambda msg: self.pose("output", msg.header, msg.pose.pose, msg.child_frame_id), reliable)
            for topic in ("/cmd_vel", "/cmd_vel_out", "/go2/manual_cmd_vel"):
                self.create_subscription(Twist, topic,
                                         lambda msg, name=topic: self.control(name, str(msg)), best_effort)
            if Request is not None:
                self.create_subscription(Request, "/api/sport/request",
                                         lambda msg: self.control("/api/sport/request", str(msg)), best_effort)

        def elapsed(self):
            return (time.monotonic_ns() - self.started) / 1e9

        def pose(self, stream, header, pose, child=None):
            self.events.append({"stream": stream, "t_rel_s": self.elapsed(),
                                "stamp": [header.stamp.sec, header.stamp.nanosec],
                                "frame_id": header.frame_id, "child_frame_id": child,
                                "position": [pose.position.x, pose.position.y, pose.position.z],
                                "orientation": [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]})

        def control(self, topic, text):
            self.control_events.append({"topic": topic, "t_rel_s": self.elapsed(), "message": text})

        def snapshot(self, interrupted):
            return {"interrupted": interrupted, "events": self.events,
                    "control_events": self.control_events, "finished_wall_ns": time.time_ns()}

    rclpy.init()
    node = Observer()
    try:
        deadline = time.monotonic() + duration
        def capture():
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
            return not rclpy.ok()
        return capture_with_atomic_result(
            capture,
            node.snapshot, output)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be finite and positive")
    raise SystemExit(run(args.duration, args.output))


if __name__ == "__main__":
    main()

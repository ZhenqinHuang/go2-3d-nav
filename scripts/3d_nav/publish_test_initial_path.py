#!/usr/bin/env python3
"""Publish one short shadow-planner Path derived from an observed TF edge."""

import argparse
import math
import time
from typing import NamedTuple


DELIVERY_GRACE_S = 0.5
NANOSECONDS_PER_SECOND = 1_000_000_000


class PathSeed(NamedTuple):
    frame_id: str
    child_frame_id: str
    stamp: object
    positions: tuple
    orientation: tuple


def time_to_nanoseconds(stamp, label):
    try:
        sec, nanosec = stamp.sec, stamp.nanosec
    except AttributeError as error:
        raise ValueError(f"{label} must have integer sec and nanosec fields") from error
    if type(sec) is not int or type(nanosec) is not int:
        raise ValueError(f"{label} must use integer sec and nanosec fields")
    if sec < 0:
        raise ValueError(f"{label} sec must be nonnegative")
    if not 0 <= nanosec < NANOSECONDS_PER_SECOND:
        raise ValueError(f"{label} nanosec must be in [0, 1000000000)")
    total = sec * NANOSECONDS_PER_SECOND + nanosec
    if total == 0:
        raise ValueError(f"{label} must be nonzero")
    return total


def _stamp_age_reason(stamp, clock, max_stamp_age, label):
    if not math.isfinite(max_stamp_age) or max_stamp_age <= 0.0:
        raise ValueError("max_stamp_age must be finite and positive")
    stamp_ns = time_to_nanoseconds(stamp, f"{label} stamp")
    clock_ns = time_to_nanoseconds(clock, "clock")
    delta_s = (clock_ns - stamp_ns) / NANOSECONDS_PER_SECOND
    if delta_s > max_stamp_age:
        return f"{label} stamp is stale by {delta_s:.9g}s"
    if delta_s < -max_stamp_age:
        return f"{label} stamp is future by {-delta_s:.9g}s"
    return None


def readiness_reason(
    seed,
    odometry,
    clock,
    subscription_count,
    parent_frame,
    child_frame,
    max_stamp_age,
):
    if seed is None:
        return "exact valid TF seed has not been observed"
    if odometry is None:
        return "matching odometry has not been observed"
    if clock is None:
        return "replay clock has not been observed"
    if type(subscription_count) is not int or subscription_count < 1:
        return "initial_path subscriber has not been discovered"
    try:
        if seed.frame_id != parent_frame:
            raise ValueError("TF parent frame does not match the configured parent")
        if seed.child_frame_id != child_frame:
            raise ValueError("TF child frame does not match the configured child")
        if odometry.header.frame_id != parent_frame:
            raise ValueError("odometry parent frame does not match the TF parent")
        if odometry.child_frame_id != child_frame:
            raise ValueError("odometry child frame does not match the TF child")
        tf_age = _stamp_age_reason(seed.stamp, clock, max_stamp_age, "TF")
        if tf_age:
            return tf_age
        odom_age = _stamp_age_reason(
            odometry.header.stamp, clock, max_stamp_age, "odometry"
        )
        if odom_age:
            return odom_age
    except (AttributeError, ValueError) as error:
        return str(error)
    return None


def update_readiness_window(ready_since, now, reason, settle_delay):
    if not math.isfinite(settle_delay) or settle_delay <= 0.0:
        raise ValueError("settle_delay must be finite and positive")
    if not math.isfinite(now) or now < 0.0:
        raise ValueError("monotonic time must be finite and nonnegative")
    if reason is not None:
        return None, False
    if ready_since is None:
        return now, False
    if not math.isfinite(ready_since) or now < ready_since:
        raise ValueError("monotonic time regressed during readiness settling")
    return ready_since, now - ready_since >= settle_delay


def derive_path_seed(message, parent_frame, child_frame, pose_count, step_m):
    if not parent_frame.strip() or not child_frame.strip():
        raise ValueError("parent and child frame names must be nonempty")
    if pose_count < 1:
        raise ValueError("pose_count must be positive")
    if not math.isfinite(step_m) or step_m <= 0.0:
        raise ValueError("step must be finite and positive")

    selected = next(
        (
            item
            for item in getattr(message, "transforms", ())
            if item.header.frame_id == parent_frame and item.child_frame_id == child_frame
        ),
        None,
    )
    if selected is None:
        raise LookupError(f"TF edge {parent_frame} -> {child_frame} was not observed")
    time_to_nanoseconds(selected.header.stamp, "TF stamp")

    translation = selected.transform.translation
    rotation = selected.transform.rotation
    values = (
        translation.x,
        translation.y,
        translation.z,
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("transform values must be finite")

    qx, qy, qz, qw = values[3:]
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        raise ValueError("transform quaternion must have nonzero norm")
    qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
    direction = (
        1.0 - 2.0 * (qy * qy + qz * qz),
        2.0 * (qx * qy + qz * qw),
        2.0 * (qx * qz - qy * qw),
    )
    positions = tuple(
        (
            translation.x + index * step_m * direction[0],
            translation.y + index * step_m * direction[1],
            translation.z + index * step_m * direction[2],
        )
        for index in range(pose_count)
    )
    return PathSeed(
        selected.header.frame_id,
        selected.child_frame_id,
        selected.header.stamp,
        positions,
        (qx, qy, qz, qw),
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parent-frame", default="camera_init")
    parser.add_argument("--child-frame", default="body")
    parser.add_argument("--tf-topic", default="/tf")
    parser.add_argument("--odom-topic", default="/Odometry")
    parser.add_argument("--clock-topic", default="/clock")
    parser.add_argument("--output-topic", default="/go2_3d_shadow/initial_path")
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--max-stamp-age", type=float, default=0.5)
    parser.add_argument("--readiness-settle-delay", type=float, default=0.5)
    parser.add_argument("--pose-count", type=int, default=3)
    parser.add_argument("--step", type=float, default=0.5)
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0.0:
        parser.error("--timeout must be finite and positive")
    if not args.parent_frame.strip() or not args.child_frame.strip():
        parser.error("frame names must be nonempty")
    if not math.isfinite(args.max_stamp_age) or args.max_stamp_age <= 0.0:
        parser.error("--max-stamp-age must be finite and positive")
    if (
        not math.isfinite(args.readiness_settle_delay)
        or args.readiness_settle_delay <= 0.0
    ):
        parser.error("--readiness-settle-delay must be finite and positive")
    if args.pose_count < 2:
        parser.error("--pose-count must be at least 2")
    if not math.isfinite(args.step) or args.step <= 0.0:
        parser.error("--step must be finite and positive")
    return args


def main(argv=None):
    args = parse_args(argv)

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage

    rclpy.init(args=None)
    node = rclpy.create_node("publish_test_initial_path")
    state = {
        "exit_code": 1,
        "seed": None,
        "odometry": None,
        "clock": None,
        "ready_since": None,
        "published_at": None,
        "last_reason": "waiting for inputs",
    }
    started = time.monotonic()

    output_qos = QoSProfile(depth=1)
    output_qos.reliability = ReliabilityPolicy.RELIABLE
    output_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    publisher = node.create_publisher(Path, args.output_topic, output_qos)

    input_qos = QoSProfile(depth=100)
    input_qos.reliability = ReliabilityPolicy.BEST_EFFORT
    input_qos.durability = DurabilityPolicy.VOLATILE

    def try_publish():
        if state["published_at"] is not None:
            return
        reason = readiness_reason(
            state["seed"],
            state["odometry"],
            state["clock"],
            publisher.get_subscription_count(),
            args.parent_frame,
            args.child_frame,
            args.max_stamp_age,
        )
        state["ready_since"], settled = update_readiness_window(
            state["ready_since"],
            time.monotonic(),
            reason,
            args.readiness_settle_delay,
        )
        state["last_reason"] = (
            reason if reason is not None
            else None if settled
            else "continuous readiness settle delay has not elapsed"
        )
        if not settled:
            return

        seed = state["seed"]
        path = Path()
        path.header.frame_id = seed.frame_id
        path.header.stamp = seed.stamp
        for x, y, z in seed.positions:
            pose = PoseStamped()
            pose.header.frame_id = seed.frame_id
            pose.header.stamp = seed.stamp
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z
            pose.pose.orientation.x = seed.orientation[0]
            pose.pose.orientation.y = seed.orientation[1]
            pose.pose.orientation.z = seed.orientation[2]
            pose.pose.orientation.w = seed.orientation[3]
            path.poses.append(pose)
        publisher.publish(path)
        state["published_at"] = time.monotonic()
        node.get_logger().info(
            f"published shadow path; holding publisher for {DELIVERY_GRACE_S:.1f}s delivery grace"
        )

    def receive_tf(message):
        if state["published_at"] is not None:
            return
        try:
            state["seed"] = derive_path_seed(
                message,
                args.parent_frame,
                args.child_frame,
                args.pose_count,
                args.step,
            )
        except LookupError:
            state["last_reason"] = "exact TF edge has not been observed"
            return
        except ValueError as error:
            state["seed"] = None
            state["ready_since"] = None
            state["last_reason"] = f"invalid TF: {error}"
            return
        try_publish()

    def receive_odometry(message):
        state["odometry"] = message
        try_publish()

    def receive_clock(message):
        state["clock"] = message.clock
        try_publish()

    def check_status():
        if state["published_at"] is not None:
            if publisher.get_subscription_count() < 1:
                node.get_logger().error("initial_path subscriber disappeared during delivery grace")
                if rclpy.ok():
                    rclpy.shutdown()
            elif time.monotonic() - state["published_at"] >= DELIVERY_GRACE_S:
                state["exit_code"] = 0
                if rclpy.ok():
                    rclpy.shutdown()
            return

        try_publish()
        if time.monotonic() - started >= args.timeout:
            node.get_logger().error(
                f"timed out without publishing: {state['last_reason']}"
            )
            if rclpy.ok():
                rclpy.shutdown()

    tf_subscription = node.create_subscription(TFMessage, args.tf_topic, receive_tf, input_qos)
    odom_subscription = node.create_subscription(
        Odometry, args.odom_topic, receive_odometry, input_qos
    )
    clock_subscription = node.create_subscription(
        Clock, args.clock_topic, receive_clock, input_qos
    )
    status_timer = node.create_timer(0.05, check_status)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_subscription(tf_subscription)
        node.destroy_subscription(odom_subscription)
        node.destroy_subscription(clock_subscription)
        node.destroy_timer(status_timer)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return state["exit_code"]


if __name__ == "__main__":
    raise SystemExit(main())

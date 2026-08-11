#!/usr/bin/env python3
"""Structured, read-only ROS 2 topic rate and stationary-odometry probe."""

import argparse
import json
import math
import os
import time


def _norm(vector):
    return math.sqrt(sum(float(value) ** 2 for value in vector))


def _yaw(quaternion):
    x, y, z, w = (float(value) for value in quaternion)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _angle_distance(left, right):
    return abs(math.atan2(math.sin(left - right), math.cos(left - right)))


def summarize_rate(
    timestamps_ns,
    frames,
    message_type,
    expected_type,
    expected_frame,
    min_count,
    min_rate_hz,
    wall_duration_s,
    max_count=None,
    window_start_ns=None,
    window_end_ns=None,
):
    explicit_window = window_start_ns is not None or window_end_ns is not None
    frames_aligned = len(frames) == len(timestamps_ns)
    outside_before_count = 0
    outside_after_count = 0
    if explicit_window:
        if (
            window_start_ns is None or window_end_ns is None
            or window_end_ns <= window_start_ns
        ):
            raise ValueError("observation window is invalid")
        wall_duration_s = (window_end_ns - window_start_ns) / 1e9
        original_timestamps = list(timestamps_ns)
        inside = [
            index for index, timestamp in enumerate(original_timestamps)
            if window_start_ns <= timestamp <= window_end_ns
        ]
        outside_before_count = sum(
            timestamp < window_start_ns for timestamp in original_timestamps
        )
        outside_after_count = sum(
            timestamp > window_end_ns for timestamp in original_timestamps
        )
        timestamps_ns = [original_timestamps[index] for index in inside]
        if frames_aligned:
            frames = [frames[index] for index in inside]
    observed_duration = (
        (timestamps_ns[-1] - timestamps_ns[0]) / 1e9
        if len(timestamps_ns) > 1 else 0.0
    )
    rate = len(timestamps_ns) / wall_duration_s if wall_duration_s > 0.0 else None
    maximum_allowed_gap = (
        max(1.0, 2.0 / min_rate_hz) if min_rate_hz > 0.0 else None
    )
    maximum_observed_gap = max(
        (
            (right - left) / 1e9
            for left, right in zip(timestamps_ns, timestamps_ns[1:])
        ),
        default=0.0,
    )
    minimum_sample_span = (
        max(0.0, wall_duration_s - maximum_allowed_gap)
        if maximum_allowed_gap is not None else 0.0
    )
    unique_frames = sorted(set(value for value in frames if value))
    failed = []
    if len(timestamps_ns) < min_count:
        failed.append("count")
    if min_rate_hz > 0.0 and (rate is None or rate < min_rate_hz):
        failed.append("rate")
    if min_rate_hz > 0.0 and (
        observed_duration < minimum_sample_span
        or maximum_observed_gap > maximum_allowed_gap
    ):
        failed.append("continuity")
    if max_count is not None and len(timestamps_ns) > max_count:
        failed.append("max_count")
    if message_type != expected_type:
        failed.append("type")
    if expected_frame and (
        not frames_aligned
        or len(frames) != len(timestamps_ns)
        or set(frames) != {expected_frame}
    ):
        failed.append("frame")
    result = {
        "valid": not failed,
        "count": len(timestamps_ns),
        "observed_duration_s": observed_duration,
        "wall_duration_s": float(wall_duration_s),
        "rate_hz": rate,
        "maximum_observed_gap_s": maximum_observed_gap,
        "maximum_allowed_gap_s": maximum_allowed_gap,
        "minimum_sample_span_s": minimum_sample_span,
        "frames": unique_frames,
        "type": message_type,
        "expected_type": expected_type,
        "expected_frame": expected_frame,
        "min_count": int(min_count),
        "min_rate_hz": float(min_rate_hz),
        "max_count": max_count,
        "failed_constraints": failed,
    }
    if explicit_window:
        leading_gap = (
            (timestamps_ns[0] - window_start_ns) / 1e9
            if timestamps_ns else wall_duration_s
        )
        trailing_gap = (
            (window_end_ns - timestamps_ns[-1]) / 1e9
            if timestamps_ns else wall_duration_s
        )
        result.update({
            "window_start_ns": int(window_start_ns),
            "window_end_ns": int(window_end_ns),
            "leading_gap_s": leading_gap,
            "trailing_gap_s": trailing_gap,
            "outside_before_count": outside_before_count,
            "outside_after_count": outside_after_count,
        })
        if "continuity" in result["failed_constraints"]:
            result["failed_constraints"].remove("continuity")
        if min_rate_hz > 0.0 and (
            leading_gap > maximum_allowed_gap
            or trailing_gap > maximum_allowed_gap
            or maximum_observed_gap > maximum_allowed_gap
        ):
            result["failed_constraints"].append("continuity")
        result["valid"] = not result["failed_constraints"]
    return result


def summarize_tf_edge(
    timestamps_ns, observed_edges, parent, child, min_count, min_rate_hz,
    wall_duration_s, format_errors=None, window_start_ns=None, window_end_ns=None,
):
    result = summarize_rate(
        timestamps_ns, [], "tf2_msgs/msg/TFMessage", "tf2_msgs/msg/TFMessage",
        None, min_count, min_rate_hz, wall_duration_s,
        window_start_ns=window_start_ns, window_end_ns=window_end_ns,
    )
    result.update({
        "edge": [parent, child],
        "observed_edges": [list(edge) for edge in sorted(set(observed_edges))],
    })
    malformed = [
        edge for edge in observed_edges
        if len(edge) != 2 or not edge[0] or not edge[1] or edge[0] == edge[1]
    ]
    errors = list(format_errors or [])
    if malformed:
        errors.append("empty-or-self-edge")
    result["format_errors"] = sorted(set(errors))
    if result["format_errors"]:
        result["valid"] = False
        result["failed_constraints"].append("format")
    return result


def summarize_odometry(
    samples,
    max_linear_speed,
    max_angular_speed,
    max_position_drift,
    max_yaw_drift,
):
    limits = {
        "max_linear_speed": float(max_linear_speed),
        "max_angular_speed": float(max_angular_speed),
        "max_position_drift": float(max_position_drift),
        "max_yaw_drift": float(max_yaw_drift),
    }
    if not samples:
        return {
            "valid": False,
            "sample_count": 0,
            **{name: None for name in limits},
            "limits": limits,
            "failed_constraints": ["odometry_samples"],
        }

    raw_values = [
        float(value)
        for sample in samples
        for field in ("position", "orientation", "linear", "angular")
        for value in sample[field]
    ]
    if not all(math.isfinite(value) for value in raw_values):
        return {
            "valid": False,
            "sample_count": len(samples),
            **{name: None for name in limits},
            "limits": limits,
            "failed_constraints": ["nonfinite"],
        }

    origin = samples[0]["position"]
    origin_yaw = _yaw(samples[0]["orientation"])
    observed = {
        "max_linear_speed": max(_norm(sample["linear"]) for sample in samples),
        "max_angular_speed": max(_norm(sample["angular"]) for sample in samples),
        "max_position_drift": max(
            _norm([value - initial for value, initial in zip(sample["position"], origin)])
            for sample in samples
        ),
        "max_yaw_drift": max(
            _angle_distance(_yaw(sample["orientation"]), origin_yaw)
            for sample in samples
        ),
    }
    names = (
        ("max_linear_speed", "linear_speed"),
        ("max_angular_speed", "angular_speed"),
        ("max_position_drift", "position_drift"),
        ("max_yaw_drift", "yaw_drift"),
    )
    failed = [label for name, label in names if observed[name] > limits[name]]
    return {
        "valid": not failed,
        "sample_count": len(samples),
        **observed,
        "limits": limits,
        "failed_constraints": failed,
    }


def _odometry_sample(message):
    position = message.pose.pose.position
    orientation = message.pose.pose.orientation
    linear = message.twist.twist.linear
    angular = message.twist.twist.angular
    return {
        "position": [position.x, position.y, position.z],
        "orientation": [orientation.x, orientation.y, orientation.z, orientation.w],
        "linear": [linear.x, linear.y, linear.z],
        "angular": [angular.x, angular.y, angular.z],
    }


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", required=True)
    parser.add_argument("--type", required=True, dest="message_type")
    parser.add_argument("--duration", required=True, type=float)
    parser.add_argument("--min-count", type=int, default=0)
    parser.add_argument("--min-rate", type=float, default=0.0)
    parser.add_argument("--max-count", type=int)
    parser.add_argument("--expected-frame")
    parser.add_argument("--reliability", choices=("best_effort", "reliable"), default="best_effort")
    parser.add_argument("--durability", choices=("volatile", "transient_local"), default="volatile")
    parser.add_argument("--fail-on-first-message", action="store_true")
    parser.add_argument("--max-linear-speed", type=float)
    parser.add_argument("--max-angular-speed", type=float)
    parser.add_argument("--max-position-drift", type=float)
    parser.add_argument("--max-yaw-drift", type=float)
    parser.add_argument("--tf-edge-parent")
    parser.add_argument("--tf-edge-child")
    parser.add_argument("--tf-edge-ready-timeout", type=float, default=10.0)
    parser.add_argument("--topic-ready-timeout", type=float)
    parser.add_argument("--ready-file")
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    if not all(math.isfinite(value) for value in (
        args.duration, args.min_rate, args.tf_edge_ready_timeout,
    )):
        raise SystemExit("duration, rate, and TF readiness timeout must be finite")
    if args.duration <= 0.0 or args.min_count < 0 or args.min_rate < 0.0:
        raise SystemExit("duration must be positive and rate/count limits nonnegative")
    if args.topic_ready_timeout is not None and (
        not math.isfinite(args.topic_ready_timeout) or args.topic_ready_timeout <= 0.0
    ):
        raise SystemExit("topic readiness timeout must be positive and finite")
    odometry_limits = (
        args.max_linear_speed,
        args.max_angular_speed,
        args.max_position_drift,
        args.max_yaw_drift,
    )
    if any(value is not None for value in odometry_limits) and not all(
        value is not None and value >= 0.0 for value in odometry_limits
    ):
        raise SystemExit("all four nonnegative stationary limits are required together")
    tf_edge = (args.tf_edge_parent, args.tf_edge_child)
    tf_requires_readiness = all(tf_edge) and args.min_rate > 0.0
    topic_requires_readiness = args.topic_ready_timeout is not None
    if any(tf_edge) and not all(tf_edge):
        raise SystemExit("both TF edge frames are required together")
    if all(tf_edge) and args.message_type != "tf2_msgs/msg/TFMessage":
        raise SystemExit("TF edge probing requires tf2_msgs/msg/TFMessage")
    if topic_requires_readiness and any(tf_edge):
        raise SystemExit("topic and TF readiness cannot be combined")
    if tf_requires_readiness and args.tf_edge_ready_timeout <= 0.0:
        raise SystemExit("TF edge readiness timeout must be positive")

    node = subscription = None
    try:
        import rclpy
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
        from rosidl_runtime_py.utilities import get_message

        message_class = get_message(args.message_type)
        rclpy.init(args=None)
        node = rclpy.create_node("stationary_topic_probe_{}".format(os.getpid()))
        qos = QoSProfile(depth=100)
        qos.reliability = (
            QoSReliabilityPolicy.RELIABLE
            if args.reliability == "reliable" else QoSReliabilityPolicy.BEST_EFFORT
        )
        qos.durability = (
            QoSDurabilityPolicy.TRANSIENT_LOCAL
            if args.durability == "transient_local" else QoSDurabilityPolicy.VOLATILE
        )
        timestamps = []
        frames = []
        odometry = []
        tf_edge_timestamps = []
        observed_edges = []
        tf_format_errors = []
        tf_observations = []
        tf_readiness_edges = []
        tf_readiness_format_errors = []
        tf_ready = not tf_requires_readiness
        topic_readiness_frames = []
        topic_ready = not topic_requires_readiness
        tf_measurement_active = all(tf_edge) and not tf_requires_readiness

        def callback(message):
            nonlocal tf_ready, topic_ready
            timestamp = time.monotonic_ns()
            if all(tf_edge):
                message_edges = [
                    (transform.header.frame_id, transform.child_frame_id)
                    for transform in message.transforms
                ]
                target_count = message_edges.count(tf_edge)
                message_errors = []
                if any(
                    len(edge) != 2 or not edge[0] or not edge[1] or edge[0] == edge[1]
                    for edge in message_edges
                ):
                    message_errors.append("empty-or-self-edge")
                if target_count > 1:
                    message_errors.append("duplicate-target-edge-in-message")
                if not tf_measurement_active:
                    tf_readiness_edges.extend(message_edges)
                    tf_readiness_format_errors.extend(message_errors)
                    if target_count == 1 and not message_errors:
                        tf_ready = True
                    return
                tf_observations.append(
                    (timestamp, message_edges, message_errors, target_count)
                )
                return

            header = getattr(message, "header", None)
            frame = getattr(header, "frame_id", None) if header is not None else None
            if topic_requires_readiness and not topic_ready:
                topic_readiness_frames.append(frame or "")
                if not args.expected_frame or frame == args.expected_frame:
                    topic_ready = True
                return
            timestamps.append(timestamp)
            frames.append(frame or "")
            if args.message_type == "nav_msgs/msg/Odometry":
                odometry.append((timestamp, _odometry_sample(message)))

        subscription = node.create_subscription(message_class, args.topic, callback, qos)
        if args.ready_file:
            flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
            if hasattr(os, "O_NOFOLLOW"):
                flags |= os.O_NOFOLLOW
            descriptor = os.open(args.ready_file, flags, 0o600)
            try:
                os.write(descriptor, json.dumps({
                    "pid": os.getpid(), "topic": args.topic,
                    "subscription_created": True,
                }, sort_keys=True, separators=(",", ":")).encode("utf-8") + b"\n")
            finally:
                os.close(descriptor)
        readiness_duration = None
        if tf_requires_readiness:
            readiness_started = time.monotonic()
            readiness_deadline = readiness_started + args.tf_edge_ready_timeout
            while time.monotonic() < readiness_deadline and not tf_ready:
                rclpy.spin_once(
                    node,
                    timeout_sec=min(0.1, max(0.0, readiness_deadline - time.monotonic())),
                )
            readiness_duration = time.monotonic() - readiness_started
        elif topic_requires_readiness:
            readiness_started = time.monotonic()
            readiness_deadline = readiness_started + args.topic_ready_timeout
            while time.monotonic() < readiness_deadline and not topic_ready:
                rclpy.spin_once(
                    node,
                    timeout_sec=min(0.1, max(0.0, readiness_deadline - time.monotonic())),
                )
            readiness_duration = time.monotonic() - readiness_started

        started = time.monotonic()
        window_start_ns = time.monotonic_ns()
        deadline = started + args.duration
        window_end_ns = window_start_ns + round(args.duration * 1e9)
        if topic_requires_readiness and not topic_ready:
            result = {
                "valid": False,
                "count": 0,
                "type": args.message_type,
                "expected_type": args.message_type,
                "expected_frame": args.expected_frame,
                "failed_constraints": ["readiness"],
                "readiness_duration_s": readiness_duration,
                "readiness_timeout_s": args.topic_ready_timeout,
                "readiness_observed_frames": sorted(set(
                    frame for frame in topic_readiness_frames if frame
                )),
            }
        elif tf_requires_readiness and not tf_ready:
            result = {
                "valid": False,
                "count": 0,
                "edge": [args.tf_edge_parent, args.tf_edge_child],
                "type": args.message_type,
                "expected_type": args.message_type,
                "failed_constraints": ["readiness"],
                "readiness_duration_s": readiness_duration,
                "readiness_timeout_s": args.tf_edge_ready_timeout,
                "readiness_observed_edges": [
                    list(edge) for edge in sorted(set(tf_readiness_edges))
                ],
                "readiness_format_errors": sorted(set(tf_readiness_format_errors)),
            }
        else:
            tf_measurement_active = all(tf_edge)
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
                if args.fail_on_first_message and timestamps:
                    break
            wall_duration = time.monotonic() - started
            result = summarize_rate(
                timestamps,
                frames,
                args.message_type,
                args.message_type,
                args.expected_frame,
                args.min_count,
                args.min_rate,
                wall_duration,
                args.max_count,
                window_start_ns if topic_requires_readiness else None,
                window_end_ns if topic_requires_readiness else None,
            )
            if topic_requires_readiness:
                result.update({
                    "readiness_duration_s": readiness_duration,
                    "readiness_timeout_s": args.topic_ready_timeout,
                    "readiness_observed_frames": sorted(set(
                        frame for frame in topic_readiness_frames if frame
                    )),
                })
            if all(tf_edge):
                window_observations = [
                    observation for observation in tf_observations
                    if window_start_ns <= observation[0] <= window_end_ns
                ]
                tf_edge_timestamps = [
                    timestamp
                    for timestamp, _, _, target_count in tf_observations
                    if target_count == 1
                ]
                observed_edges = [
                    edge
                    for _, message_edges, _, _ in window_observations
                    for edge in message_edges
                ]
                tf_format_errors = [
                    error
                    for _, _, message_errors, _ in window_observations
                    for error in message_errors
                ]
                result = summarize_tf_edge(
                    tf_edge_timestamps, observed_edges, args.tf_edge_parent,
                    args.tf_edge_child, args.min_count, args.min_rate, args.duration,
                    tf_format_errors, window_start_ns, window_end_ns,
                )
                result.update({
                    "readiness_duration_s": readiness_duration,
                    "readiness_timeout_s": args.tf_edge_ready_timeout,
                    "readiness_observed_edges": [
                        list(edge) for edge in sorted(set(tf_readiness_edges))
                    ],
                    "readiness_format_errors": sorted(set(tf_readiness_format_errors)),
                })
        result.update({
            "topic": args.topic,
            "qos": {
                "depth": 100,
                "reliability": args.reliability,
                "durability": args.durability,
            },
        })
        if all(value is not None for value in odometry_limits):
            stationary_samples = [
                sample for timestamp, sample in odometry
                if not topic_requires_readiness
                or window_start_ns <= timestamp <= window_end_ns
            ]
            stationary = summarize_odometry(stationary_samples, *odometry_limits)
            result["stationary"] = stationary
            if not stationary["valid"]:
                result["valid"] = False
                result["failed_constraints"].append("stationary")
        print(json.dumps(result, sort_keys=True, separators=(",", ":")), flush=True)
        return 0 if result["valid"] else 1
    except Exception as error:
        print(json.dumps({
            "valid": False,
            "topic": args.topic,
            "type": args.message_type,
            "error": str(error),
        }, sort_keys=True, separators=(",", ":")), flush=True)
        return 2
    finally:
        try:
            if node is not None and subscription is not None:
                node.destroy_subscription(subscription)
            if node is not None:
                node.destroy_node()
            if "rclpy" in locals() and rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())

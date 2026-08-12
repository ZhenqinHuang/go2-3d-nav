#!/usr/bin/env python3
"""Pure fail-closed gates used by the stationary sensor capture script."""

import argparse
import errno
import hashlib
import json
import math
import os
import re
import sqlite3
import time
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath


class GateError(ValueError):
    pass


class DiscoveryPending(GateError):
    pass


def append_phase(path, phase, state, exit_code, reason, timestamp=None):
    path = Path(path)
    if path.is_symlink():
        raise GateError("phase evidence symlink is forbidden")
    path.parent.mkdir(parents=True, exist_ok=True)
    record = {
        "timestamp": timestamp or datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "phase": str(phase),
        "state": str(state),
        "exit_code": int(exit_code),
        "reason": str(reason),
    }
    flags = os.O_WRONLY | os.O_CREAT | os.O_APPEND
    if hasattr(os, "O_NOFOLLOW"):
        flags |= os.O_NOFOLLOW
    descriptor = os.open(str(path), flags, 0o600)
    try:
        os.write(descriptor, (json.dumps(record, sort_keys=True, separators=(",", ":")) + "\n").encode("utf-8"))
    finally:
        os.close(descriptor)
    return record


def _node_path(name, namespace):
    namespace = namespace.strip()
    name = name.strip()
    if name.startswith("/"):
        return name
    if not namespace or namespace == "/":
        return "/" + name
    return namespace.rstrip("/") + "/" + name


def _policy(value, name):
    normalized = value.strip().lower()
    prefixes = (
        "rmw_qos_policy_{}_".format(name),
        "{}_policy_".format(name),
    )
    for prefix in prefixes:
        if normalized.startswith(prefix):
            normalized = normalized[len(prefix):]
    return normalized


def require_unique_fast_node(nodes, allow_pending=False):
    normalized = [line.strip() for line in nodes if line.strip()]
    if "/laserMapping" in normalized:
        raise GateError("legacy /laserMapping node is forbidden")
    wrong_identity = [
        node for node in normalized
        if node != "/laser_mapping"
        and node.rsplit("/", 1)[-1] in ("laser_mapping", "laserMapping")
    ]
    if wrong_identity:
        raise GateError("FAST node has a wrong namespace or legacy identity")
    count = normalized.count("/laser_mapping")
    if count == 0 and allow_pending:
        raise DiscoveryPending("/laser_mapping node is not discovered yet")
    if count != 1:
        raise GateError("expected exactly one /laser_mapping node")
    return "/laser_mapping"


def parse_topic_info(text):
    type_match = re.search(r"(?m)^Type: (\S+)$", text)
    count_match = re.search(r"(?m)^Publisher count: (\d+)$", text)
    if not type_match or not count_match:
        raise GateError("topic info is missing type or publisher count")
    pattern = re.compile(
        r"(?m)^Node name: (?P<name>[^\r\n]+)\r?\n"
        r"Node namespace: (?P<namespace>[^\r\n]+)\r?\n"
        r"Topic type: (?P<type>[^\r\n]+)\r?\n"
        r"Endpoint type: (?P<endpoint>[^\r\n]+)\r?\n"
        r"GID: (?P<gid>[^\r\n]+)\r?\n"
        r"QoS profile:\r?\n"
        r"  Reliability: (?P<reliability>[^\r\n]+)\r?\n"
        r"  Durability: (?P<durability>[^\r\n]+)$"
    )
    endpoints = []
    for match in pattern.finditer(text):
        endpoints.append({
            "node": _node_path(match.group("name"), match.group("namespace")),
            "type": match.group("type").strip(),
            "endpoint_type": match.group("endpoint").strip().upper(),
            "gid": match.group("gid").strip(),
            "qos": {
                "reliability": _policy(match.group("reliability"), "reliability"),
                "durability": _policy(match.group("durability"), "durability"),
            },
        })
    return {
        "type": type_match.group(1),
        "publisher_count": int(count_match.group(1)),
        "endpoints": endpoints,
    }


def validate_topic_owner(
    topic_info,
    expected_node,
    expected_type,
    reliability,
    durability,
    allow_pending=False,
):
    publishers = [
        endpoint for endpoint in topic_info["endpoints"]
        if endpoint["endpoint_type"] == "PUBLISHER"
    ]
    if topic_info["type"] != expected_type:
        raise GateError("topic type does not match")
    if topic_info["publisher_count"] == 0 and not publishers and allow_pending:
        raise DiscoveryPending("topic publisher is not discovered yet")
    if topic_info["publisher_count"] != 1 or len(publishers) != 1:
        raise GateError("topic must have exactly one publisher endpoint")
    publisher = publishers[0]
    expected_qos = {
        "reliability": reliability,
        "durability": durability,
    }
    if publisher["type"] != expected_type:
        raise GateError("topic type does not match")
    if publisher["node"] != expected_node:
        raise GateError("topic publisher node does not match")
    if not publisher["gid"]:
        raise GateError("topic publisher GID is empty")
    if publisher["qos"] != expected_qos:
        raise GateError("topic publisher QoS does not match")
    return {
        "node": publisher["node"],
        "gid": publisher["gid"],
        "type": expected_type,
        "qos": expected_qos,
    }


def _qos_policy_name(value, policy_name):
    name = getattr(value, "name", None)
    if not name:
        raise GateError("ROS QoS policy has no stable enum name")
    return _policy(str(name), policy_name)


def _endpoint_gid(value):
    try:
        encoded = bytes(value).hex()
    except (TypeError, ValueError) as error:
        raise GateError("ROS endpoint GID is not byte-like") from error
    if not encoded:
        raise GateError("ROS endpoint GID is empty")
    return encoded


def _normalized_gid(value):
    normalized = str(value).replace(".", "").lower()
    if not re.fullmatch(r"[0-9a-f]{48}", normalized):
        raise GateError("topic publisher GID is not 24 bytes")
    return normalized


def _expected_owner(path, expected_node, expected_type, reliability, durability):
    owner = json.loads(Path(path).read_text(encoding="utf-8"))
    expected_qos = {"reliability": reliability, "durability": durability}
    if set(owner) != {"node", "gid", "type", "qos"}:
        raise GateError("expected owner evidence has an invalid schema")
    if owner["node"] != expected_node or owner["type"] != expected_type:
        raise GateError("expected owner evidence does not match the monitor contract")
    if owner["qos"] != expected_qos:
        raise GateError("expected owner evidence QoS does not match")
    owner["gid"] = _normalized_gid(owner["gid"])
    return owner


def _validate_monitored_owner(topic_info, expected_owner, ready):
    publishers = [
        endpoint for endpoint in topic_info["endpoints"]
        if endpoint["endpoint_type"] == "PUBLISHER"
    ]
    if not publishers and topic_info["publisher_count"] == 0 and not ready:
        raise DiscoveryPending("topic publisher is not discovered yet")
    if topic_info["publisher_count"] != 1 or len(publishers) != 1:
        raise GateError("topic must have exactly one publisher endpoint")
    publisher = publishers[0]
    if publisher["type"] != expected_owner["type"]:
        raise GateError("topic type does not match")
    if publisher["qos"] != expected_owner["qos"]:
        raise GateError("topic publisher QoS does not match")
    if publisher["gid"] != expected_owner["gid"]:
        raise GateError("topic publisher GID does not match")
    if publisher["node"] != expected_owner["node"]:
        if not ready:
            raise DiscoveryPending("topic publisher node metadata is not stable yet")
        raise GateError("topic publisher node does not match")
    return dict(expected_owner)


def _atomic_json(path, payload, exclusive=False):
    path = Path(path)
    if path.is_symlink():
        raise GateError("evidence symlink is forbidden")
    temporary = path.with_name("{}.partial.{}".format(path.name, os.getpid()))
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL
    if hasattr(os, "O_NOFOLLOW"):
        flags |= os.O_NOFOLLOW
    descriptor = os.open(str(temporary), flags, 0o600)
    try:
        os.write(descriptor, (json.dumps(
            payload, sort_keys=True, separators=(",", ":")
        ) + "\n").encode("utf-8"))
    finally:
        os.close(descriptor)
    if exclusive and path.exists():
        temporary.unlink()
        raise GateError("ready evidence already exists")
    os.replace(str(temporary), str(path))


def monitor_topic_owner(
    topic, expected_node, expected_type, reliability, durability,
    expected_owner_path, evidence_path, ready_path, duration, poll_seconds=1.0,
):
    if duration <= 0.0 or poll_seconds < 0.5:
        raise GateError("owner monitor duration/poll interval is invalid")
    expected_owner = _expected_owner(
        expected_owner_path, expected_node, expected_type, reliability, durability,
    )
    import rclpy

    node = None
    try:
        rclpy.init(args=None)
        node = rclpy.create_node("stationary_owner_monitor_{}".format(os.getpid()))
        deadline = time.monotonic() + duration
        ready = False
        while time.monotonic() < deadline:
            endpoints = node.get_publishers_info_by_topic(topic)
            topic_info = {
                "type": expected_type,
                "publisher_count": len(endpoints),
                "endpoints": [{
                    "node": _node_path(endpoint.node_name, endpoint.node_namespace),
                    "type": endpoint.topic_type,
                    "endpoint_type": "PUBLISHER",
                    "gid": _endpoint_gid(endpoint.endpoint_gid),
                    "qos": {
                        "reliability": _qos_policy_name(
                            endpoint.qos_profile.reliability, "reliability"
                        ),
                        "durability": _qos_policy_name(
                            endpoint.qos_profile.durability, "durability"
                        ),
                    },
                } for endpoint in endpoints],
            }
            observed = {
                "valid": False,
                "topic": topic,
                "ready": ready,
                "observed_monotonic_ns": time.monotonic_ns(),
                "publisher_count": len(endpoints),
                "endpoints": topic_info["endpoints"],
            }
            _atomic_json(evidence_path, observed)
            try:
                owner = _validate_monitored_owner(topic_info, expected_owner, ready)
            except DiscoveryPending:
                rclpy.spin_once(node, timeout_sec=min(
                    poll_seconds, max(0.0, deadline - time.monotonic())
                ))
                continue
            observed.update(valid=True, owner=owner)
            _atomic_json(evidence_path, observed)
            if not ready:
                _atomic_json(ready_path, {
                    "valid": True, "topic": topic, "owner": owner,
                }, exclusive=True)
                ready = True
            rclpy.spin_once(node, timeout_sec=min(
                poll_seconds, max(0.0, deadline - time.monotonic())
            ))
        return {"valid": True, "topic": topic}
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def publisher_snapshot(topics):
    snapshot = {}
    for topic in sorted(topics):
        topic_info = topics[topic]
        if topic_info is None:
            snapshot[topic] = []
            continue
        parsed_publishers = [
            endpoint for endpoint in topic_info["endpoints"]
            if endpoint["endpoint_type"] == "PUBLISHER"
        ]
        if topic_info["publisher_count"] != len(parsed_publishers):
            raise GateError("declared publisher endpoint count does not match parsed endpoints")
        snapshot[topic] = sorted(
            ({
                "node": endpoint["node"],
                "gid": endpoint["gid"],
                "type": endpoint["type"],
                "qos": endpoint["qos"],
            } for endpoint in topic_info["endpoints"]
             if endpoint["endpoint_type"] == "PUBLISHER"),
            key=lambda endpoint: (endpoint["node"], endpoint["gid"]),
        )
    return snapshot


def compare_publisher_snapshots(before, after):
    if before != after:
        raise GateError("publisher set changed")
    return True


def node_graph_snapshot(nodes):
    return sorted({node.strip() for node in nodes if node.strip()})


def compare_node_graphs(before, after):
    if before != after:
        raise GateError("node graph changed")
    return True


_HELPER_NODE_PREFIX = {
    "control_cmd": "/stationary_topic_probe_",
    "control_manual": "/stationary_topic_probe_",
    "control_api": "/stationary_topic_probe_",
    "stationary_monitor": "/stationary_topic_probe_",
    "unitree_bridge": "/unitree_pose_bridge_node",
    "manual_observer": "/unitree_pose_manual_observer",
    "tf_dynamic_watchdog": "/stationary_owner_monitor_",
    "tf_static_watchdog": "/stationary_owner_monitor_",
}


def classify_node_graph_convergence(before, after, registered_processes, alive_pids):
    before = node_graph_snapshot(before)
    after = node_graph_snapshot(after)
    removed = sorted(set(before) - set(after))
    if removed:
        raise GateError("ambient node was removed: {}".format(",".join(removed)))
    if len(set(registered_processes.values())) != len(registered_processes):
        raise GateError("registered helper PIDs are duplicated")
    expected = {}
    for role, pid in registered_processes.items():
        if role not in _HELPER_NODE_PREFIX or not isinstance(pid, int) or pid <= 0:
            raise GateError("registered helper identity is invalid")
        expected[_HELPER_NODE_PREFIX[role] + str(pid)] = pid
    added = sorted(set(after) - set(before))
    unregistered = [node for node in added if node not in expected]
    if unregistered:
        raise GateError("added node is not registered: {}".format(",".join(unregistered)))
    alive = [node for node in added if expected[node] in alive_pids]
    if alive:
        raise GateError("registered helper PID is still alive: {}".format(",".join(alive)))
    return {
        "converged": not added,
        "pending": bool(added),
        "pending_nodes": added,
    }


def _registered_processes(entries):
    result = {}
    for entry in entries:
        if "=" not in entry:
            raise GateError("process entry must be ROLE=FILE")
        role, raw_path = entry.split("=", 1)
        path = Path(raw_path)
        if role in result or role not in _HELPER_NODE_PREFIX:
            raise GateError("registered helper role is invalid or duplicated")
        if path.is_symlink() or not path.is_file():
            raise GateError("registered helper process evidence is invalid")
        match = re.fullmatch(r"pid=([1-9][0-9]*)\npgid=([1-9][0-9]*)\n?", path.read_text(encoding="utf-8"))
        if not match or match.group(1) != match.group(2):
            raise GateError("registered helper process evidence is malformed")
        result[role] = int(match.group(1))
    if len(set(result.values())) != len(result):
        raise GateError("registered helper PIDs are duplicated")
    return result


def _alive_pids(pids):
    alive = set()
    for pid in pids:
        try:
            os.kill(pid, 0)
            alive.add(pid)
        except ProcessLookupError:
            pass
        except PermissionError:
            alive.add(pid)
        except OSError as error:
            if error.errno == errno.ESRCH or getattr(error, "winerror", None) == 87:
                continue
            if error.errno == errno.EPERM:
                alive.add(pid)
                continue
            raise
    return alive


def parse_topic_info_or_none(text):
    if re.search(r"(?i)unknown topic|topic .* does not appear", text):
        return None
    return parse_topic_info(text)


def require_zero_publishers(text):
    topic_info = parse_topic_info_or_none(text)
    if topic_info is None:
        return {"publisher_count": 0, "publishers": []}
    publishers = [
        endpoint for endpoint in topic_info["endpoints"]
        if endpoint["endpoint_type"] == "PUBLISHER"
    ]
    if topic_info["publisher_count"] != 0 or publishers:
        raise GateError("isolated capture requires zero ambient TF publishers")
    return {"publisher_count": 0, "publishers": []}


def parse_tf_edges(text):
    try:
        import yaml
        documents = list(yaml.safe_load_all(text))
    except Exception as error:
        raise GateError("invalid TF YAML: {}".format(error)) from error
    edges = []
    for document in documents:
        if not isinstance(document, dict):
            continue
        for transform in document.get("transforms", []):
            try:
                parent = transform["header"]["frame_id"]
                child = transform["child_frame_id"]
            except (KeyError, TypeError) as error:
                raise GateError("malformed TF transform") from error
            if not isinstance(parent, str) or not parent or not isinstance(child, str) or not child:
                raise GateError("empty TF edge")
            edges.append((parent, child))
    return edges


def validate_tf_edge_owner(
    tf_yaml,
    topic_info,
    parent,
    child,
    expected_node,
    reliability,
    durability,
):
    edge = (parent, child)
    if edge not in parse_tf_edges(tf_yaml):
        raise GateError("required TF edge is absent")
    owner = validate_topic_owner(
        topic_info,
        expected_node,
        "tf2_msgs/msg/TFMessage",
        reliability,
        durability,
    )
    return {"edge": [parent, child], "owner": owner}


def validate_tf_edge_probe(
    probe, topic_info, parent, child, expected_node, reliability, durability,
):
    if probe.get("valid") is not True or probe.get("edge") != [parent, child]:
        raise GateError("structured TF edge probe did not validate the required edge")
    owner = validate_topic_owner(
        topic_info, expected_node, "tf2_msgs/msg/TFMessage", reliability, durability,
    )
    return {"edge": [parent, child], "owner": owner, "probe": probe}


def validate_d435_identity(observed, expected):
    required = {
        "vid", "pid", "sdk_serial", "asic_serial", "firmware", "usb_path",
        "depth_profile", "color_profile", "global_time_enabled",
    }
    if set(expected) != required:
        raise GateError("expected D435 identity fields are incomplete")
    for key in sorted(required):
        if observed.get(key) != expected[key]:
            raise GateError("D435 {} does not match".format(key))
    return {key: expected[key] for key in expected}


def _field(text, name):
    match = re.search(r"(?mi)^\s*{}\s*:\s*(\S.*?)\s*$".format(re.escape(name)), text)
    if not match:
        raise GateError("D435 observation is missing {}".format(name))
    return match.group(1).strip()


def parse_d435_observation(lsusb_text, udev_text, realsense_text, params):
    identifiers = re.findall(r"\bID ([0-9A-Fa-f]{4}):([0-9A-Fa-f]{4})\b", lsusb_text)
    if len(identifiers) != 1:
        raise GateError("expected exactly one D435 USB VID/PID")
    serials = re.findall(r"(?m)^ID_SERIAL_SHORT=(\S+)$", udev_text)
    if len(serials) != 1:
        raise GateError("expected exactly one D435 ASIC serial")
    required_params = {
        "depth_profile", "color_profile", "depth_global_time_enabled",
        "color_global_time_enabled",
    }
    if set(params) != required_params:
        raise GateError("D435 runtime parameter evidence is incomplete")
    if params["depth_global_time_enabled"] != params["color_global_time_enabled"]:
        raise GateError("D435 global-time settings differ between streams")
    product_id = _field(realsense_text, "Product Id").lower()
    if product_id != identifiers[0][1].lower():
        raise GateError("D435 SDK and USB product IDs differ")
    asic_serial = _field(realsense_text, "Asic Serial Number")
    if asic_serial != serials[0]:
        raise GateError("D435 SDK and udev ASIC serials differ")
    return {
        "vid": identifiers[0][0].lower(),
        "pid": identifiers[0][1].lower(),
        "sdk_serial": _field(realsense_text, "Serial Number"),
        "asic_serial": asic_serial,
        "firmware": _field(realsense_text, "Firmware Version"),
        "usb_path": _field(realsense_text, "Physical Port"),
        "depth_profile": params["depth_profile"],
        "color_profile": params["color_profile"],
        "global_time_enabled": params["depth_global_time_enabled"],
    }


def _sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def validate_bag_integrity(bag):
    bag = Path(bag).resolve()
    if not bag.is_dir():
        raise GateError("bag directory is missing")
    metadata_path = bag / "metadata.yaml"
    try:
        import yaml
        information = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))[
            "rosbag2_bagfile_information"
        ]
        declared = information["relative_file_paths"]
    except Exception as error:
        raise GateError("invalid bag metadata: {}".format(error)) from error
    if not isinstance(declared, list) or not declared:
        raise GateError("metadata relative files are empty")
    normalized = []
    for value in declared:
        if not isinstance(value, str) or not value or "\\" in value:
            raise GateError("invalid metadata relative file")
        relative = PurePosixPath(value)
        if relative.is_absolute() or ".." in relative.parts:
            raise GateError("metadata traversal is forbidden")
        if relative.suffix != ".db3":
            raise GateError("metadata file is not a .db3 fragment")
        normalized.append(relative.as_posix())
    if len(set(normalized)) != len(normalized):
        raise GateError("duplicate metadata fragment")
    actual = sorted(path.name for path in bag.glob("*.db3") if path.is_file())
    missing = sorted(set(normalized) - set(actual))
    extra = sorted(set(actual) - set(normalized))
    if missing:
        raise GateError("missing bag fragment: {}".format(missing))
    if extra:
        raise GateError("extra bag fragment: {}".format(extra))
    files = []
    for relative in normalized:
        database = (bag / relative).resolve()
        try:
            database.relative_to(bag)
        except ValueError as error:
            raise GateError("bag fragment escaped bag root") from error
        connection = sqlite3.connect(database.as_uri() + "?mode=ro", uri=True)
        try:
            rows = [row[0] for row in connection.execute("PRAGMA integrity_check")]
        finally:
            connection.close()
        if rows != ["ok"]:
            raise GateError("SQLite integrity check failed for {}".format(relative))
        files.append({
            "path": relative,
            "size_bytes": database.stat().st_size,
            "sha256": _sha256(database),
            "integrity_check": "ok",
        })
    return {
        "metadata_verified": True,
        "relative_file_paths": normalized,
        "metadata_sha256": _sha256(metadata_path),
        "files": files,
    }


def _deserialize_header_frame(payload, message_type):
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        message = deserialize_message(payload, get_message(message_type))
        return message.header.frame_id
    except Exception as error:
        raise GateError("offline message frame deserialization failed: {}".format(error)) from error


def validate_raw_bag_rates(
        bag, specifications, minimum_duration_s, window_start_ns, window_end_ns,
        frame_extractor=None,
        allow_extra_topics=False):
    integrity = validate_bag_integrity(bag)
    bag = Path(bag).resolve()
    if not isinstance(specifications, list) or not specifications:
        raise GateError("raw bag topic specifications are empty")
    expected = {}
    required_keys = {"name", "type", "frame", "min_rate_hz"}
    for specification in specifications:
        if not isinstance(specification, dict) or set(specification) != required_keys:
            raise GateError("raw bag topic specification is invalid")
        name = specification["name"]
        if not isinstance(name, str) or not name.startswith("/") or name in expected:
            raise GateError("raw bag topic name is invalid or duplicated")
        message_type = specification["type"]
        frame = specification["frame"]
        minimum_rate = float(specification["min_rate_hz"])
        if not isinstance(message_type, str) or not message_type \
                or not isinstance(frame, str) or not frame \
                or not math.isfinite(minimum_rate) or minimum_rate <= 0.0:
            raise GateError("raw bag topic constraints are invalid")
        expected[name] = {
            "type": message_type, "frame": frame, "min_rate_hz": minimum_rate,
        }
    minimum_duration_s = float(minimum_duration_s)
    if not math.isfinite(minimum_duration_s) or minimum_duration_s <= 0.0:
        raise GateError("raw bag minimum duration must be positive")
    try:
        window_start_ns = int(window_start_ns)
        window_end_ns = int(window_end_ns)
    except (TypeError, ValueError) as error:
        raise GateError("raw bag observation window is invalid") from error
    if window_start_ns < 0 or window_end_ns <= window_start_ns:
        raise GateError("raw bag observation window is invalid")
    window_duration_s = (window_end_ns - window_start_ns) / 1e9
    if window_duration_s < minimum_duration_s:
        raise GateError("raw bag observation window duration is below minimum")

    try:
        import yaml
        information = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))[
            "rosbag2_bagfile_information"
        ]
        declared_total = int(information["message_count"])
        declared_topics = {}
        for entry in information["topics_with_message_count"]:
            metadata = entry["topic_metadata"]
            key = (metadata["name"], metadata["type"])
            if key in declared_topics:
                raise GateError("metadata topic identity is duplicated")
            declared_topics[key] = int(entry["message_count"])
    except GateError:
        raise
    except Exception as error:
        raise GateError("raw bag metadata is invalid: {}".format(error)) from error

    observations = {name: {"timestamps": [], "frames": []} for name in expected}
    observed_types = {name: set() for name in expected}
    observed_all_counts = {}
    frame_extractor = frame_extractor or _deserialize_header_frame
    for relative in integrity["relative_file_paths"]:
        database = (bag / relative).resolve()
        connection = sqlite3.connect(database.as_uri() + "?mode=ro", uri=True)
        try:
            topic_rows = connection.execute(
                "SELECT id, name, type, serialization_format FROM topics ORDER BY id"
            ).fetchall()
            topic_by_id = {}
            topic_names = set()
            for topic_id, name, message_type, serialization_format in topic_rows:
                if name in topic_names:
                    raise GateError("raw bag topic identity is duplicated: {}".format(name))
                if serialization_format != "cdr":
                    raise GateError("raw bag serialization format is not cdr: {}".format(name))
                topic_names.add(name)
                if name not in expected:
                    if not allow_extra_topics:
                        raise GateError("raw bag contains unexpected topic: {}".format(name))
                    topic_by_id[int(topic_id)] = (name, message_type, False)
                    continue
                observed_types[name].add(message_type)
                topic_by_id[int(topic_id)] = (name, message_type, True)
            for topic_id, timestamp, payload in connection.execute(
                    "SELECT topic_id, timestamp, data FROM messages ORDER BY id"):
                if int(topic_id) not in topic_by_id:
                    raise GateError("raw bag message references an unknown topic")
                name, message_type, is_expected = topic_by_id[int(topic_id)]
                key = (name, message_type)
                observed_all_counts[key] = observed_all_counts.get(key, 0) + 1
                if not is_expected:
                    continue
                timestamps = observations[name]["timestamps"]
                timestamp = int(timestamp)
                if timestamps and timestamp <= timestamps[-1]:
                    raise GateError("raw bag recorder timestamp regression on {}".format(name))
                timestamps.append(timestamp)
                observations[name]["frames"].append(frame_extractor(payload, message_type))
        except sqlite3.DatabaseError as error:
            raise GateError("raw bag SQLite query failed: {}".format(error)) from error
        finally:
            connection.close()

    results = {}
    for name, constraints in expected.items():
        if observed_types[name] != {constraints["type"]}:
            raise GateError("raw bag topic type mismatch on {}".format(name))
        timestamps = observations[name]["timestamps"]
        frames = observations[name]["frames"]
        window_timestamps = [
            value for value in timestamps if window_start_ns <= value <= window_end_ns
        ]
        if len(window_timestamps) < 2:
            raise GateError("raw bag topic has fewer than two messages: {}".format(name))
        duration_s = (window_timestamps[-1] - window_timestamps[0]) / 1e9
        rate_hz = len(window_timestamps) / window_duration_s
        gaps = [
            (right - left) / 1e9
            for left, right in zip(window_timestamps, window_timestamps[1:])
        ]
        max_gap_s = max(gaps)
        maximum_allowed_gap_s = max(1.0, 2.0 / constraints["min_rate_hz"])
        leading_gap_s = (window_timestamps[0] - window_start_ns) / 1e9
        trailing_gap_s = (window_end_ns - window_timestamps[-1]) / 1e9
        if leading_gap_s > maximum_allowed_gap_s:
            raise GateError("raw bag leading gap exceeds limit on {}".format(name))
        if trailing_gap_s > maximum_allowed_gap_s:
            raise GateError("raw bag trailing gap exceeds limit on {}".format(name))
        if rate_hz < constraints["min_rate_hz"]:
            raise GateError("raw bag rate is below minimum on {}".format(name))
        if max_gap_s > maximum_allowed_gap_s:
            raise GateError("raw bag maximum gap exceeds limit on {}".format(name))
        if len(frames) != len(timestamps) or set(frames) != {constraints["frame"]}:
            raise GateError("raw bag frame coverage failed on {}".format(name))
        results[name] = {
            "count": len(window_timestamps), "bag_count": len(timestamps),
            "duration_s": duration_s, "window_duration_s": window_duration_s,
            "rate_hz": rate_hz,
            "max_gap_s": max_gap_s, "frame": constraints["frame"],
            "leading_gap_s": leading_gap_s, "trailing_gap_s": trailing_gap_s,
            "type": constraints["type"],
        }
    if declared_topics != observed_all_counts \
            or declared_total != sum(observed_all_counts.values()):
        raise GateError("raw bag metadata message counts do not match SQLite")
    return {"valid": True, "integrity": integrity, "topics": results}


VALIDATOR_CATEGORY_KEYS = (
    "missing", "stale", "time_regressions", "frame_check_errors",
    "type_mismatches", "qos_mismatches", "duration_constraints",
    "provenance_constraints", "recorder_time_regressions", "clock_skew",
)


def classify_validator_result(payload, exit_code, expected_topic_ids=None):
    actual_topic_ids = set(payload.get("topics", {}))
    topics_exact = (
        expected_topic_ids is None or actual_topic_ids == set(expected_topic_ids)
    )
    complete = {
        "raw_success": True,
        "fusion_complete": True,
        "validator_valid": True,
        "failed_edge_groups": [],
    }
    if exit_code == 0 and payload.get("valid") is True and topics_exact:
        return complete

    tf_static = payload.get("topics", {}).get("tf_static", {})
    failed_edges = sorted(
        name for name, result in tf_static.get("edge_groups", {}).items()
        if result.get("valid") is False
    )
    expected_edges = ["d435_extrinsic", "lidar_extrinsic"]
    other_topics_valid = all(
        result.get("valid") is True
        for name, result in payload.get("topics", {}).items()
        if name != "tf_static"
    )
    categories_clear = all(payload.get(key) == [] for key in VALIDATOR_CATEGORY_KEYS)
    exact_frames = payload.get("frames") == ["tf_static"]
    reasons = tf_static.get("reasons", [])
    reason_edges = sorted({
        edge for edge in expected_edges
        if any(edge in reason and "absent" in reason for reason in reasons)
    })
    partial = (
        exit_code == 1
        and payload.get("valid") is False
        and tf_static.get("valid") is False
        and other_topics_valid
        and categories_clear
        and exact_frames
        and failed_edges == expected_edges
        and reason_edges == expected_edges
        and len(reasons) == 2
        and topics_exact
    )
    return {
        "raw_success": partial,
        "fusion_complete": False,
        "validator_valid": False,
        "failed_edge_groups": failed_edges,
    }


def _read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    node = subparsers.add_parser("unique-node")
    node.add_argument("--input", required=True)
    node.add_argument("--allow-pending", action="store_true")
    owner = subparsers.add_parser("topic-owner")
    owner.add_argument("--input", required=True)
    owner.add_argument("--node", required=True)
    owner.add_argument("--type", required=True, dest="message_type")
    owner.add_argument("--reliability", required=True)
    owner.add_argument("--durability", required=True)
    owner.add_argument("--allow-pending", action="store_true")
    owner_watch = subparsers.add_parser("topic-owner-watch")
    owner_watch.add_argument("--topic", required=True)
    owner_watch.add_argument("--node", required=True)
    owner_watch.add_argument("--type", required=True, dest="message_type")
    owner_watch.add_argument("--reliability", required=True)
    owner_watch.add_argument("--durability", required=True)
    owner_watch.add_argument("--expected-owner", required=True)
    owner_watch.add_argument("--evidence", required=True)
    owner_watch.add_argument("--ready-file", required=True)
    owner_watch.add_argument("--duration", required=True, type=float)
    owner_watch.add_argument("--poll-seconds", type=float, default=1.0)
    tf_owner = subparsers.add_parser("tf-edge-owner")
    tf_owner.add_argument("--tf-yaml", required=True)
    tf_owner.add_argument("--topic-info", required=True)
    tf_owner.add_argument("--parent", required=True)
    tf_owner.add_argument("--child", required=True)
    tf_owner.add_argument("--node", required=True)
    tf_owner.add_argument("--reliability", required=True)
    tf_owner.add_argument("--durability", required=True)
    tf_probe = subparsers.add_parser("tf-edge-probe")
    tf_probe.add_argument("--probe", required=True)
    tf_probe.add_argument("--topic-info", required=True)
    tf_probe.add_argument("--parent", required=True)
    tf_probe.add_argument("--child", required=True)
    tf_probe.add_argument("--node", required=True)
    tf_probe.add_argument("--reliability", required=True)
    tf_probe.add_argument("--durability", required=True)
    snapshot = subparsers.add_parser("publisher-snapshot")
    snapshot.add_argument("--entry", action="append", required=True)
    compare = subparsers.add_parser("compare-publishers")
    compare.add_argument("--before", required=True)
    compare.add_argument("--after", required=True)
    zero_publishers = subparsers.add_parser("zero-publishers")
    zero_publishers.add_argument("--input", required=True)
    graph = subparsers.add_parser("node-graph")
    graph.add_argument("--input", required=True)
    graph_compare = subparsers.add_parser("compare-node-graphs")
    graph_compare.add_argument("--before", required=True)
    graph_compare.add_argument("--after", required=True)
    graph_convergence = subparsers.add_parser("node-graph-convergence")
    graph_convergence.add_argument("--before", required=True)
    graph_convergence.add_argument("--after", required=True)
    graph_convergence.add_argument("--process", action="append", required=True)
    d435 = subparsers.add_parser("d435-identity")
    d435.add_argument("--lsusb", required=True)
    d435.add_argument("--udev", required=True)
    d435.add_argument("--realsense", required=True)
    d435.add_argument("--params", required=True)
    d435.add_argument("--expected", required=True)
    bag = subparsers.add_parser("bag-integrity")
    bag.add_argument("--bag", required=True)
    raw_bag = subparsers.add_parser("raw-bag-rates")
    raw_bag.add_argument("--bag", required=True)
    raw_bag.add_argument("--spec", required=True)
    raw_bag.add_argument("--minimum-duration", required=True, type=float)
    raw_bag.add_argument("--window-start-ns", required=True, type=int)
    raw_bag.add_argument("--window-end-ns", required=True, type=int)
    raw_bag.add_argument("--allow-extra-topics", action="store_true")
    validator = subparsers.add_parser("validator")
    validator.add_argument("--input", required=True)
    validator.add_argument("--exit-code", required=True, type=int)
    validator.add_argument("--contract", required=True)
    phase = subparsers.add_parser("phase")
    phase.add_argument("--output", required=True)
    phase.add_argument("--phase", required=True)
    phase.add_argument("--state", required=True)
    phase.add_argument("--exit-code", required=True, type=int)
    phase.add_argument("--reason", required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "unique-node":
            result = {"node": require_unique_fast_node(
                Path(args.input).read_text(encoding="utf-8").splitlines(),
                allow_pending=args.allow_pending,
            )}
        elif args.command == "topic-owner":
            result = validate_topic_owner(
                parse_topic_info(Path(args.input).read_text(encoding="utf-8")),
                args.node, args.message_type, args.reliability, args.durability,
                allow_pending=args.allow_pending,
            )
        elif args.command == "topic-owner-watch":
            result = monitor_topic_owner(
                args.topic, args.node, args.message_type, args.reliability,
                args.durability, args.expected_owner, args.evidence, args.ready_file,
                args.duration, args.poll_seconds,
            )
        elif args.command == "tf-edge-owner":
            result = validate_tf_edge_owner(
                Path(args.tf_yaml).read_text(encoding="utf-8"),
                parse_topic_info(Path(args.topic_info).read_text(encoding="utf-8")),
                args.parent, args.child, args.node, args.reliability, args.durability,
            )
        elif args.command == "tf-edge-probe":
            result = validate_tf_edge_probe(
                _read_json(args.probe),
                parse_topic_info(Path(args.topic_info).read_text(encoding="utf-8")),
                args.parent, args.child, args.node, args.reliability, args.durability,
            )
        elif args.command == "publisher-snapshot":
            entries = {}
            for value in args.entry:
                if "=" not in value:
                    raise GateError("publisher snapshot entry must be TOPIC=FILE")
                topic, path = value.split("=", 1)
                entries[topic] = parse_topic_info_or_none(
                    Path(path).read_text(encoding="utf-8")
                )
            result = publisher_snapshot(entries)
        elif args.command == "compare-publishers":
            compare_publisher_snapshots(_read_json(args.before), _read_json(args.after))
            result = {"unchanged": True}
        elif args.command == "zero-publishers":
            result = require_zero_publishers(Path(args.input).read_text(encoding="utf-8"))
        elif args.command == "node-graph":
            result = {"nodes": node_graph_snapshot(
                Path(args.input).read_text(encoding="utf-8").splitlines()
            )}
        elif args.command == "compare-node-graphs":
            compare_node_graphs(_read_json(args.before)["nodes"], _read_json(args.after)["nodes"])
            result = {"unchanged": True}
        elif args.command == "node-graph-convergence":
            registered = _registered_processes(args.process)
            result = classify_node_graph_convergence(
                _read_json(args.before)["nodes"],
                _read_json(args.after)["nodes"],
                registered,
                _alive_pids(registered.values()),
            )
        elif args.command == "d435-identity":
            observed = parse_d435_observation(
                Path(args.lsusb).read_text(encoding="utf-8"),
                Path(args.udev).read_text(encoding="utf-8"),
                Path(args.realsense).read_text(encoding="utf-8"),
                _read_json(args.params),
            )
            result = validate_d435_identity(observed, _read_json(args.expected))
        elif args.command == "bag-integrity":
            result = validate_bag_integrity(args.bag)
        elif args.command == "raw-bag-rates":
            result = validate_raw_bag_rates(
                args.bag, _read_json(args.spec), args.minimum_duration,
                args.window_start_ns, args.window_end_ns,
                allow_extra_topics=args.allow_extra_topics,
            )
        elif args.command == "validator":
            contract = _read_json(args.contract)
            expected_ids = [item["id"] for item in contract["inputs"]]
            if len(expected_ids) != len(set(expected_ids)):
                raise GateError("contract input IDs are duplicated")
            result = classify_validator_result(
                _read_json(args.input), args.exit_code, expected_ids,
            )
        else:
            result = append_phase(
                args.output, args.phase, args.state, args.exit_code, args.reason
            )
        print(json.dumps(result, sort_keys=True, separators=(",", ":")))
        if result.get("pending") is True:
            return 3
        return 0 if result.get("raw_success", True) else 1
    except DiscoveryPending as error:
        print(json.dumps({"valid": False, "pending": True, "error": str(error)}, sort_keys=True))
        return 3
    except Exception as error:
        print(json.dumps({"valid": False, "error": str(error)}, sort_keys=True))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

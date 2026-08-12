#!/usr/bin/env python3
"""Fail-closed ROS 2 SQLite bag contract validator; publishes nothing."""

import argparse
import hashlib
import json
import re
import sqlite3
from pathlib import Path, PurePosixPath


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def natural_path_key(path):
    return [int(part) if part.isdigit() else part.lower()
            for part in re.split(r"(\d+)", path.as_posix())]


def load_bag_metadata(metadata_path):
    try:
        import yaml
    except (ImportError, ModuleNotFoundError) as error:
        raise RuntimeError(
            "metadata.yaml exists but PyYAML is unavailable; install python3-yaml"
        ) from error
    try:
        document = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
        information = document["rosbag2_bagfile_information"]
    except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
        raise ValueError(f"invalid ROS 2 metadata.yaml: {error}") from error
    if not isinstance(information, dict):
        raise ValueError("invalid ROS 2 metadata.yaml information object")
    return information


def resolve_bag_files(bag):
    bag = Path(bag)
    requested_file = bag.resolve() if bag.is_file() and bag.suffix == ".db3" else None
    if requested_file:
        root = requested_file.parent
    elif bag.is_dir():
        root = bag.resolve()
    else:
        raise ValueError("bag is neither a directory nor a .db3 file")
    actual = {
        path.resolve().relative_to(root).as_posix(): path.resolve()
        for path in root.rglob("*.db3") if path.is_file()
    }
    metadata_path = root / "metadata.yaml"
    if metadata_path.is_file():
        information = load_bag_metadata(metadata_path)
        declared = information.get("relative_file_paths")
        if not isinstance(declared, list) or not declared:
            raise ValueError("metadata relative_file_paths must be a nonempty list")
        normalized = []
        seen = set()
        for value in declared:
            if not isinstance(value, str) or not value or "\\" in value:
                raise ValueError("metadata fragment path must be a nonempty POSIX path")
            relative = PurePosixPath(value)
            if relative.is_absolute() or ".." in relative.parts:
                raise ValueError("metadata fragment path is absolute or contains traversal")
            normalized_value = relative.as_posix()
            if normalized_value in seen:
                raise ValueError(f"duplicate metadata fragment path: {normalized_value}")
            seen.add(normalized_value)
            normalized.append(normalized_value)
        missing = sorted(set(normalized) - set(actual))
        extra = sorted(set(actual) - set(normalized))
        if missing:
            raise ValueError(f"missing declared .db3 fragments: {missing}")
        if extra:
            raise ValueError(f"extra undeclared .db3 fragments: {extra}")
        databases = [actual[value] for value in normalized]
        if requested_file and (len(databases) != 1 or databases[0] != requested_file):
            raise ValueError("single .db3 input conflicts with a multi-fragment metadata bag")
        return root, databases, information, metadata_path

    databases = sorted(actual.values(), key=natural_path_key)
    if not databases:
        raise ValueError("bag contains no ROS 2 .db3 files")
    if requested_file and (len(databases) != 1 or databases[0] != requested_file):
        raise ValueError("single .db3 input has sibling fragments; use the bag directory")
    return root, databases, None, None


def metadata_topic_counts(information):
    entries = information.get("topics_with_message_count")
    if not isinstance(entries, list):
        raise ValueError("metadata topics_with_message_count must be a list")
    counts = {}
    for entry in entries:
        try:
            metadata = entry["topic_metadata"]
            key = (metadata["name"], metadata["type"])
            count = entry["message_count"]
        except (KeyError, TypeError) as error:
            raise ValueError("invalid metadata topic message count entry") from error
        if (not isinstance(key[0], str) or not isinstance(key[1], str)
                or not isinstance(count, int) or count < 0):
            raise ValueError("invalid metadata topic identity or message count")
        counts[key] = counts.get(key, 0) + count
    return counts


def read_sqlite_observations(bag, contract, frame_extractor):
    root, databases, metadata, metadata_path = resolve_bag_files(bag)
    candidate_keys = {
        (candidate["topic"], candidate["type"])
        for logical in contract["inputs"] for candidate in logical["candidates"]
    }
    candidate_names = {name for name, _ in candidate_keys}
    topics = {}
    actual_counts = {}
    actual_total = 0
    first_timestamp = None
    last_timestamp = None
    for database in databases:
        connection = sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True)
        try:
            topic_rows = connection.execute(
                "SELECT id, name, type, serialization_format, offered_qos_profiles FROM topics"
            ).fetchall()
            by_id = {}
            for topic_id, name, message_type, serialization, qos in topic_rows:
                key = (name, message_type)
                count = connection.execute(
                    "SELECT COUNT(*) FROM messages WHERE topic_id=?", (topic_id,)
                ).fetchone()[0]
                actual_counts[key] = actual_counts.get(key, 0) + count
                if name in candidate_names:
                    topic = topics.setdefault(key, {
                        "name": name,
                        "type": message_type,
                        "serialization_formats": set(),
                        "qos_profiles": [],
                        "messages": [],
                    })
                    topic["serialization_formats"].add(serialization)
                    if qos:
                        topic["qos_profiles"].append(qos)
                    if key in candidate_keys:
                        by_id[topic_id] = topic

            aggregate = connection.execute(
                "SELECT COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages"
            ).fetchone()
            actual_total += aggregate[0]
            if aggregate[1] is not None:
                first_timestamp = (aggregate[1] if first_timestamp is None
                                   else min(first_timestamp, aggregate[1]))
                last_timestamp = (aggregate[2] if last_timestamp is None
                                  else max(last_timestamp, aggregate[2]))

            if by_id:
                placeholders = ",".join("?" for _ in by_id)
                query = (
                    "SELECT id, topic_id, timestamp, data FROM messages "
                    f"WHERE topic_id IN ({placeholders}) ORDER BY id"
                )
                for _, topic_id, timestamp, data in connection.execute(query, tuple(by_id)):
                    topic = by_id[topic_id]
                    event = {"recorder_timestamp_ns": int(timestamp)}
                    try:
                        event["observation"] = frame_extractor(topic["type"], bytes(data))
                        event["extraction_error"] = None
                    except Exception as error:
                        event["observation"] = None
                        event["extraction_error"] = str(error)
                    topic["messages"].append(event)
        except sqlite3.DatabaseError as error:
            raise ValueError(f"invalid rosbag2 SQLite database {database.name}: {error}") from error
        finally:
            connection.close()

    if metadata is not None:
        declared_total = metadata.get("message_count")
        if not isinstance(declared_total, int) or declared_total < 0:
            raise ValueError("metadata aggregate message count is invalid")
        if actual_total != declared_total:
            raise ValueError(
                f"aggregate message count mismatch: metadata={declared_total}, actual={actual_total}"
            )
        declared_counts = metadata_topic_counts(metadata)
        if actual_counts != declared_counts:
            raise ValueError(
                f"per-topic message count mismatch: metadata={declared_counts}, actual={actual_counts}"
            )

    hashed_files = [*databases]
    if metadata_path is not None:
        hashed_files.append(metadata_path)
    combined = hashlib.sha256()
    file_provenance = []
    for path in hashed_files:
        digest = sha256_file(path)
        relative = path.resolve().relative_to(root).as_posix()
        combined.update(relative.encode("utf-8") + b"\0" + bytes.fromhex(digest))
        file_provenance.append({"path": relative, "sha256": digest, "size_bytes": path.stat().st_size})
    duration_s = ((last_timestamp - first_timestamp) / 1e9
                  if first_timestamp is not None else 0.0)
    provenance = {
        "bag_path": str(root.resolve()),
        "database_files": [path.resolve().relative_to(root).as_posix() for path in databases],
        "files": file_provenance,
        "start_timestamp_ns": first_timestamp,
        "end_timestamp_ns": last_timestamp,
        "metadata_verified": metadata is not None,
        "metadata_degraded": metadata is None,
    }
    return topics, duration_s, combined.hexdigest(), provenance


def ros_frame_extractor(message_type, payload):
    """Deserialize only header/TF frame identities using the active ROS 2 runtime."""
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except (ImportError, ModuleNotFoundError) as error:
        raise RuntimeError(f"ROS 2 deserialization unavailable: {error}") from error
    try:
        message = deserialize_message(payload, get_message(message_type))
    except Exception as error:
        raise RuntimeError(f"cannot deserialize {message_type}: {error}") from error

    def stamp_ns(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    if hasattr(message, "transforms"):
        return {
            "frame_ids": [transform.header.frame_id for transform in message.transforms],
            "child_frame_ids": [transform.child_frame_id for transform in message.transforms],
            "edges": [
                [transform.header.frame_id, transform.child_frame_id]
                for transform in message.transforms
            ],
            "header_stamp_ns": None,
            "edge_stamps": [
                [
                    transform.header.frame_id,
                    transform.child_frame_id,
                    stamp_ns(transform.header.stamp),
                ]
                for transform in message.transforms
            ],
        }
    frame_ids = [message.header.frame_id] if hasattr(message, "header") else []
    child_frame_ids = ([message.child_frame_id]
                       if hasattr(message, "child_frame_id") else [])
    return {
        "frame_ids": frame_ids,
        "child_frame_ids": child_frame_ids,
        "edges": [],
        "header_stamp_ns": stamp_ns(message.header.stamp) if hasattr(message, "header") else None,
        "edge_stamps": [],
    }


def parse_qos_profiles(offered_profiles):
    profiles = []
    for offered in offered_profiles:
        chunks = re.split(r"(?m)^[ \t]*-[ \t]+", offered.lower())
        chunks = chunks[1:] if len(chunks) > 1 else chunks
        for chunk in chunks:
            policies = dict(re.findall(
                r"(?m)^[ \t]*([a-z][a-z0-9_]*)[ \t]*:[ \t]*([a-z0-9_]+)[ \t]*$",
                chunk,
            ))
            if policies:
                profiles.append(policies)
    return profiles


def qos_reasons(expected, offered_profiles):
    if not expected:
        return []
    if not offered_profiles:
        return ["required QoS metadata is absent"]
    profiles = parse_qos_profiles(offered_profiles)
    if not profiles:
        return ["required QoS metadata is unparseable"]
    numeric_names = {
        "reliability": {"0": "system_default", "1": "reliable", "2": "best_effort", "3": "unknown"},
        "durability": {"0": "system_default", "1": "transient_local", "2": "volatile", "3": "unknown"},
    }

    def normalize(policy, value):
        normalized = " ".join(str(value).strip().lower().split())
        normalized = numeric_names.get(policy, {}).get(normalized, normalized)
        for prefix in (
            f"rmw_qos_policy_{policy}_", f"{policy}policy.", f"{policy}_policy_",
        ):
            if normalized.startswith(prefix):
                return normalized[len(prefix):]
        return normalized

    def profile_matches(profile):
        for policy, accepted in expected.items():
            accepted = [accepted] if isinstance(accepted, str) else accepted
            actual = profile.get(policy.lower())
            if actual is None:
                return False
            policy = policy.lower()
            accepted_values = {normalize(policy, value) for value in accepted}
            if normalize(policy, actual) not in accepted_values:
                return False
        return True

    if any(profile_matches(profile) for profile in profiles):
        return []
    return ["no single offered QoS profile satisfies all required policies"]


def frame_reasons(logical, frame_observations, extraction_errors):
    reasons = list(dict.fromkeys(extraction_errors))
    for field in ("frame_ids", "child_frame_ids"):
        expected = logical.get(field, [])
        if not expected:
            continue
        observed = [value for item in frame_observations for value in item.get(field, [])]
        if not observed:
            reasons.append(f"no {field} observed")
        elif any(not isinstance(value, str) or not value.strip() for value in observed):
            reasons.append(f"empty {field} observed")
        elif not set(observed).intersection(expected):
            reasons.append(f"{field} {sorted(set(observed))} do not include any expected value {expected}")
        elif not logical.get("allow_additional_frames") and not set(observed).issubset(expected):
            reasons.append(f"unexpected {field} observed: {sorted(set(observed) - set(expected))}")

    edge_groups = logical.get("required_edge_groups", [])
    if edge_groups:
        observed_edges = []
        malformed = False
        for item in frame_observations:
            for edge in item.get("edges", []):
                if not isinstance(edge, (list, tuple)) or len(edge) != 2:
                    malformed = True
                    continue
                parent, child = edge
                if (not isinstance(parent, str) or not parent.strip()
                        or not isinstance(child, str) or not child.strip()):
                    malformed = True
                    continue
                observed_edges.append((parent, child))
        if malformed:
            reasons.append("malformed or empty TF edge observed")
        observed_set = set(observed_edges)
        allowed_edges = set()
        for group in edge_groups:
            alternatives = {tuple(edge) for edge in group["alternatives"]}
            allowed_edges.update(alternatives)
            if not observed_set.intersection(alternatives):
                reasons.append(f"required TF edge group {group['id']} is absent")
        if (not logical.get("allow_additional_edges")
                and not observed_set.issubset(allowed_edges)):
            reasons.append(f"unexpected TF edges observed: {sorted(observed_set - allowed_edges)}")
    return reasons


def timing_metrics(timestamps, bag_end_ns):
    regressions = sum(
        current < previous
        for previous, current in zip(timestamps, timestamps[1:])
    )
    positive_gaps = [
        (current - previous) / 1e9
        for previous, current in zip(timestamps, timestamps[1:])
        if current >= previous
    ]
    duration_s = ((max(timestamps) - min(timestamps)) / 1e9
                  if timestamps else 0.0)
    return {
        "count": len(timestamps),
        "duration_s": duration_s,
        "rate_hz": ((len(timestamps) - 1) / duration_s
                    if len(timestamps) > 1 and duration_s > 0 else None),
        "max_gap_s": max(positive_gaps, default=None),
        "age_at_bag_end_s": ((bag_end_ns - max(timestamps)) / 1e9
                             if timestamps and bag_end_ns is not None else None),
        "time_regressions": regressions,
    }


def dynamic_timing_reasons(logical, metrics, expected_count):
    reasons = []
    categories = set()
    if metrics["count"] < expected_count:
        reasons.append(
            f"header timestamps missing for {expected_count - metrics['count']} message(s)"
        )
        categories.add("stale")
    if metrics["time_regressions"]:
        reasons.append(f"{metrics['time_regressions']} timestamp regression(s)")
        categories.add("time_regression")
    if metrics["count"] < 2:
        reasons.append("dynamic input requires at least two header timestamps")
        categories.add("stale")
    elif metrics["duration_s"] <= 0:
        reasons.append("header timestamps have a non-increasing span")
        categories.add("stale")
    if (metrics["max_gap_s"] is not None
            and metrics["max_gap_s"] > logical["max_gap_s"]):
        reasons.append(
            f"max gap {metrics['max_gap_s']:.9g}s exceeds {logical['max_gap_s']}s"
        )
        categories.add("stale")
    if metrics["rate_hz"] is not None and metrics["rate_hz"] < logical["min_hz"]:
        reasons.append(
            f"rate {metrics['rate_hz']:.9g}Hz is below {logical['min_hz']}Hz"
        )
        categories.add("stale")
    maximum_age = logical.get("max_age_s")
    if (maximum_age is not None and metrics["age_at_bag_end_s"] is not None
            and metrics["age_at_bag_end_s"] > maximum_age):
        reasons.append(
            f"age at bag end {metrics['age_at_bag_end_s']:.9g}s exceeds {maximum_age}s"
        )
        categories.add("stale")
    elif (maximum_age is not None and metrics["age_at_bag_end_s"] is not None
          and metrics["age_at_bag_end_s"] < -maximum_age):
        reasons.append(
            "future/clock-skew age "
            f"{metrics['age_at_bag_end_s']:.9g}s is below {-maximum_age}s"
        )
        categories.update(("stale", "clock_skew"))
    minimum_duration = logical.get("min_duration_s", 0.0)
    if metrics["duration_s"] < minimum_duration:
        reasons.append(
            f"duration {metrics['duration_s']:.9g}s is below {minimum_duration}s"
        )
        categories.add("duration")
    return reasons, categories


def edge_group_timing(logical, timestamped_observations, bag_end_ns):
    results = {}
    categories = set()
    for group in logical.get("required_edge_groups", []):
        alternatives = {tuple(edge) for edge in group["alternatives"]}
        recorder_timestamps = []
        message_timestamps = []
        for recorder_timestamp, observation in timestamped_observations:
            observed = {
                tuple(edge) for edge in observation.get("edges", [])
                if isinstance(edge, (list, tuple)) and len(edge) == 2
                and all(isinstance(value, str) and value.strip() for value in edge)
            }
            if observed.intersection(alternatives):
                recorder_timestamps.append(recorder_timestamp)
                accepted_stamps = [
                    edge[2] for edge in observation.get("edge_stamps", [])
                    if isinstance(edge, (list, tuple)) and len(edge) == 3
                    and tuple(edge[:2]) in alternatives and type(edge[2]) is int
                ]
                if accepted_stamps:
                    message_timestamps.append(accepted_stamps[0])

        recorder = timing_metrics(recorder_timestamps, bag_end_ns)
        message = timing_metrics(message_timestamps, bag_end_ns)
        reasons = []

        if logical.get("static"):
            minimum_count = group.get("min_count", logical.get("min_count", 1))
            if recorder["count"] < minimum_count:
                reasons.append(
                    f"count {recorder['count']} is below static minimum {minimum_count}"
                )
                categories.add("frame")
        else:
            timing_reasons, timing_categories = dynamic_timing_reasons(
                logical, message, recorder["count"]
            )
            reasons.extend(timing_reasons)
            categories.update(timing_categories)

        results[group["id"]] = {
            "valid": not reasons,
            "alternatives": [list(edge) for edge in group["alternatives"]],
            "count": recorder["count"] if logical.get("static") else message["count"],
            "duration_s": message["duration_s"],
            "rate_hz": message["rate_hz"],
            "max_gap_s": message["max_gap_s"],
            "age_at_bag_end_s": message["age_at_bag_end_s"],
            "time_regressions": message["time_regressions"],
            "recorder_timing": recorder,
            "message_timing": {
                **message, "valid": not reasons, "reasons": reasons,
            },
            "reasons": reasons,
        }
    return results, categories


def evaluate_candidate(logical, selected, bag_end_ns=None):
    result = {
        "valid": False,
        "selected_topic": selected["name"],
        "selected_type": selected["type"],
        "count": len(selected["messages"]),
        "duration_s": 0.0,
        "rate_hz": None,
        "max_gap_s": None,
        "age_at_bag_end_s": None,
        "frames": {"frame_ids": [], "child_frame_ids": []},
        "edge_groups": {},
        "recorder_timing": timing_metrics([], bag_end_ns),
        "message_timing": None,
        "reasons": [],
    }
    categories = set()
    if not selected["messages"]:
        result["reasons"].append("required topic has zero messages")
        categories.add("missing")
        result["edge_groups"], edge_categories = edge_group_timing(
            logical, [], bag_end_ns
        )
        categories.update(edge_categories)
        return result, categories

    timestamps = [event["recorder_timestamp_ns"] for event in selected["messages"]]
    recorder_timing = timing_metrics(timestamps, bag_end_ns)
    result["recorder_timing"] = recorder_timing
    if recorder_timing["time_regressions"]:
        result["reasons"].append(
            f"recorder timestamp regression(s): {recorder_timing['time_regressions']}"
        )
        categories.add("recorder_time_regression")
    result.update({
        "duration_s": recorder_timing["duration_s"],
        "rate_hz": recorder_timing["rate_hz"],
        "max_gap_s": recorder_timing["max_gap_s"],
        "age_at_bag_end_s": recorder_timing["age_at_bag_end_s"],
    })
    if logical.get("static") and len(timestamps) < logical.get("min_count", 1):
        result["reasons"].append("static input has too few messages")
        categories.add("missing")

    observations = []
    timestamped_observations = []
    extraction_errors = []
    for event in selected["messages"]:
        observation = event.get("observation")
        error = event.get("extraction_error")
        if error:
            extraction_errors.append(error)
        elif not isinstance(observation, dict):
            extraction_errors.append("frame extractor returned a non-object")
        else:
            observations.append(observation)
            timestamped_observations.append(
                (event["recorder_timestamp_ns"], observation)
            )
    for field in ("frame_ids", "child_frame_ids"):
        result["frames"][field] = sorted({
            value for item in observations for value in item.get(field, [])
            if isinstance(value, str)
        })
    result["frames"]["edges"] = sorted({
        tuple(edge) for item in observations for edge in item.get("edges", [])
        if isinstance(edge, (list, tuple)) and len(edge) == 2
        and all(isinstance(value, str) for value in edge)
    })
    frames = frame_reasons(logical, observations, extraction_errors)
    if frames:
        result["reasons"].extend(frames)
        categories.add("frame")
    if extraction_errors:
        categories.add("frame_check_error")

    header_timestamps = [
        observation.get("header_stamp_ns") for observation in observations
        if type(observation.get("header_stamp_ns")) is int
    ]
    message_timing = timing_metrics(header_timestamps, bag_end_ns)
    if logical.get("static"):
        result["message_timing"] = {
            **message_timing, "valid": True, "reasons": [],
        }
    elif not logical.get("required_edge_groups"):
        timing_reasons, timing_categories = dynamic_timing_reasons(
            logical, message_timing, len(selected["messages"])
        )
        result["message_timing"] = {
            **message_timing, "valid": not timing_reasons, "reasons": timing_reasons,
        }
        result["reasons"].extend(timing_reasons)
        categories.update(timing_categories)
        result.update({
            "duration_s": message_timing["duration_s"],
            "rate_hz": message_timing["rate_hz"],
            "max_gap_s": message_timing["max_gap_s"],
            "age_at_bag_end_s": message_timing["age_at_bag_end_s"],
        })

    edge_groups, edge_categories = edge_group_timing(
        logical, timestamped_observations, bag_end_ns
    )
    result["edge_groups"] = edge_groups
    categories.update(edge_categories)

    qos = qos_reasons(logical.get("qos"), selected["qos_profiles"])
    if qos:
        result["reasons"].extend(qos)
        categories.add("qos_mismatch")
    result["serialization_formats"] = sorted(selected["serialization_formats"])
    result["qos_metadata_available"] = bool(selected["qos_profiles"])
    result["valid"] = not categories
    return result, categories


def evaluate_input(logical, topics, bag_end_ns=None):
    candidate_results = []
    combined_categories = set()
    for candidate in logical["candidates"]:
        selected = topics.get((candidate["topic"], candidate["type"]))
        if selected is None:
            continue
        result, categories = evaluate_candidate(logical, selected, bag_end_ns)
        candidate_results.append(result)
        combined_categories.update(categories)

    valid_candidates = [result for result in candidate_results if result["valid"]]
    if valid_candidates:
        selected_result = dict(valid_candidates[0])
        selected_result["candidate_results"] = candidate_results
        return selected_result, set()

    names = {candidate["topic"] for candidate in logical["candidates"]}
    expected_keys = {
        (candidate["topic"], candidate["type"]) for candidate in logical["candidates"]
    }
    wrong_types = sorted({
        message_type for (name, message_type) in topics
        if name in names and (name, message_type) not in expected_keys
    })
    if candidate_results:
        aggregate = dict(candidate_results[0])
        aggregate["selected_topic"] = None
        aggregate["selected_type"] = None
        aggregate["valid"] = False
        if len(candidate_results) > 1:
            aggregate["reasons"] = [
                f"{result['selected_topic']} [{result['selected_type']}]: "
                + "; ".join(result["reasons"])
                for result in candidate_results
            ]
        if wrong_types:
            aggregate["reasons"].append(f"type mismatch: observed {wrong_types}")
            combined_categories.add("type_mismatch")
        aggregate["candidate_results"] = candidate_results
        return aggregate, combined_categories

    reason = (f"type mismatch: observed {wrong_types}" if wrong_types
              else "required topic is missing")
    category = "type_mismatch" if wrong_types else "missing"
    edge_groups, edge_categories = edge_group_timing(logical, [], bag_end_ns)
    return {
        "valid": False, "selected_topic": None, "selected_type": None,
        "count": 0, "duration_s": 0.0, "rate_hz": None, "max_gap_s": None,
        "age_at_bag_end_s": None,
        "frames": {"frame_ids": [], "child_frame_ids": [], "edges": []},
        "edge_groups": edge_groups,
        "recorder_timing": timing_metrics([], bag_end_ns),
        "message_timing": None,
        "reasons": [reason], "candidate_results": [],
    }, {category, *edge_categories}


def validate_observations(topics, duration_s, bag_sha256, provenance, contract):
    results = {}
    category_lists = {
        "missing": [], "stale": [], "time_regressions": [], "frames": [],
        "frame_check_errors": [], "type_mismatches": [], "qos_mismatches": [],
        "duration_constraints": [], "provenance_constraints": [],
        "recorder_time_regressions": [],
        "clock_skew": [],
    }
    category_keys = {
        "missing": "missing", "stale": "stale",
        "time_regression": "time_regressions", "frame": "frames",
        "frame_check_error": "frame_check_errors",
        "type_mismatch": "type_mismatches", "qos_mismatch": "qos_mismatches",
        "duration": "duration_constraints",
        "recorder_time_regression": "recorder_time_regressions",
        "clock_skew": "clock_skew",
    }
    for logical in contract["inputs"]:
        result, categories = evaluate_input(
            logical, topics, provenance.get("end_timestamp_ns")
        )
        results[logical["id"]] = result
        for category in categories:
            category_lists[category_keys[category]].append(logical["id"])

    minimum_bag_duration = contract.get("minimum_bag_duration_s", 0.0)
    if duration_s < minimum_bag_duration:
        category_lists["duration_constraints"].append("bag")
    if contract.get("require_verified_metadata") and not provenance.get("metadata_verified"):
        category_lists["provenance_constraints"].append("metadata")
    valid = (all(result["valid"] for result in results.values())
             and not category_lists["duration_constraints"]
             and not category_lists["provenance_constraints"])
    return {
        "valid": valid,
        "duration_s": duration_s,
        "bag_sha256": bag_sha256,
        "provenance": provenance,
        "topics": results,
        **category_lists,
    }


def validate_bag(bag, contract, frame_extractor=ros_frame_extractor):
    topics, duration_s, bag_sha256, provenance = read_sqlite_observations(
        bag, contract, frame_extractor
    )
    return validate_observations(topics, duration_s, bag_sha256, provenance, contract)


def error_summary(error, bag):
    return {
        "valid": False, "duration_s": 0.0, "bag_sha256": None,
        "provenance": {"bag_path": str(Path(bag).resolve())}, "topics": {},
        "missing": [], "stale": [], "time_regressions": [], "frames": [],
        "frame_check_errors": [], "type_mismatches": [], "qos_mismatches": [],
        "duration_constraints": [], "provenance_constraints": [],
        "recorder_time_regressions": [],
        "clock_skew": [],
        "error": str(error),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="Validate the read-only 3D navigation rosbag contract")
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--bag", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        contract = json.loads(args.config.read_text(encoding="utf-8"))
        summary = validate_bag(args.bag, contract)
    except Exception as error:
        summary = error_summary(error, args.bag)
    print(json.dumps(summary, sort_keys=True, separators=(",", ":")))
    return 0 if summary["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

import importlib.util
import json
import sqlite3
import subprocess
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
VALIDATOR = ROOT / "scripts/3d_nav/validate_feasibility_bag.py"
CONFIG = ROOT / "config/3d_nav/feasibility_topics.yaml"


def load_validator():
    spec = importlib.util.spec_from_file_location("validate_feasibility_bag", VALIDATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def validator():
    return load_validator()


@pytest.fixture
def contract():
    return {
        "schema_version": 1,
        "minimum_bag_duration_s": 0.2,
        "inputs": [
            {
                "id": "odom",
                "candidates": [{"topic": "/Odometry", "type": "nav_msgs/msg/Odometry"}],
                "min_hz": 5.0,
                "max_gap_s": 0.15,
                "frame_ids": ["camera_init"],
                "child_frame_ids": ["body"],
            },
            {
                "id": "registered",
                "candidates": [{"topic": "/cloud_registered", "type": "sensor_msgs/msg/PointCloud2"}],
                "min_hz": 5.0,
                "max_gap_s": 0.15,
                "frame_ids": ["camera_init"],
            },
            {
                "id": "body",
                "candidates": [{"topic": "/cloud_registered_body", "type": "sensor_msgs/msg/PointCloud2"}],
                "min_hz": 5.0,
                "max_gap_s": 0.15,
                "frame_ids": ["body"],
            },
            {
                "id": "tf",
                "candidates": [{"topic": "/tf", "type": "tf2_msgs/msg/TFMessage"}],
                "min_hz": 5.0,
                "max_gap_s": 0.15,
                "required_edge_groups": [{
                    "id": "fast_lio_pose",
                    "alternatives": [["camera_init", "body"]],
                }],
                "allow_additional_edges": True,
            },
            {
                "id": "tf_static",
                "candidates": [{"topic": "/tf_static", "type": "tf2_msgs/msg/TFMessage"}],
                "static": True,
                "min_count": 1,
                "required_edge_groups": [{
                    "id": "lidar_extrinsic",
                    "alternatives": [["body", "livox_frame"]],
                }],
                "allow_additional_edges": True,
            },
            {
                "id": "depth",
                "candidates": [
                    {"topic": "/aligned_depth", "type": "sensor_msgs/msg/Image"},
                    {"topic": "/depth_points", "type": "sensor_msgs/msg/PointCloud2"},
                ],
                "min_hz": 5.0,
                "max_gap_s": 0.15,
                "frame_ids": ["d435_depth_optical_frame"],
            },
        ],
    }


def create_bag(tmp_path, contract, *, omit=None, empty=None, wrong_type=None,
               stale=None, regression=None, empty_frame=None):
    bag = tmp_path / "bag"
    bag.mkdir()
    database = bag / "capture_0.db3"
    connection = sqlite3.connect(database)
    connection.executescript(
        """
        CREATE TABLE topics(
          id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,
          serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL);
        CREATE TABLE messages(
          id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,
          timestamp INTEGER NOT NULL, data BLOB NOT NULL);
        """
    )
    topic_id = 1
    message_id = 1
    for logical in contract["inputs"]:
        if logical["id"] == omit:
            continue
        candidate = logical["candidates"][0]
        message_type = ("std_msgs/msg/String" if logical["id"] == wrong_type
                        else candidate["type"])
        qos = "durability: transient_local" if logical.get("static") else "reliability: best_effort"
        connection.execute(
            "INSERT INTO topics VALUES (?, ?, ?, 'cdr', ?)",
            (topic_id, candidate["topic"], message_type, qos),
        )
        if logical["id"] != empty:
            timestamps = [0] if logical.get("static") else [0, 100_000_000, 200_000_000]
            if logical["id"] == stale:
                timestamps = [0, 100_000_000, 400_000_000]
            if logical["id"] == regression:
                timestamps = [0, 200_000_000, 100_000_000]
            for timestamp in timestamps:
                edges = [group["alternatives"][0]
                         for group in logical.get("required_edge_groups", [])]
                frame_ids = ([edge[0] for edge in edges] if edges
                             else list(logical.get("frame_ids", ["frame"])))
                child_frame_ids = ([edge[1] for edge in edges] if edges
                                   else list(logical.get("child_frame_ids", [])))
                if logical["id"] == empty_frame:
                    frame_ids = [""]
                payload = json.dumps({
                    "frame_ids": frame_ids,
                    "child_frame_ids": child_frame_ids,
                    "edges": edges or list(zip(frame_ids, child_frame_ids)),
                    "header_stamp_ns": timestamp,
                    "edge_stamps": [
                        [edge[0], edge[1], timestamp]
                        for edge in (edges or list(zip(frame_ids, child_frame_ids)))
                    ],
                }).encode()
                connection.execute(
                    "INSERT INTO messages VALUES (?, ?, ?, ?)",
                    (message_id, topic_id, timestamp, payload),
                )
                message_id += 1
        topic_id += 1
    connection.commit()
    connection.close()
    write_metadata(bag)
    return bag


def write_metadata(bag, relative_file_paths=None):
    relative_file_paths = relative_file_paths or sorted(
        path.name for path in bag.glob("*.db3")
    )
    topic_counts = {}
    total = 0
    for relative in relative_file_paths:
        database = bag / relative
        if not database.is_file():
            continue
        connection = sqlite3.connect(database)
        topics = {
            topic_id: (name, message_type, serialization, qos)
            for topic_id, name, message_type, serialization, qos
            in connection.execute(
                "SELECT id, name, type, serialization_format, offered_qos_profiles FROM topics"
            )
        }
        for topic_id, count in connection.execute(
                "SELECT topic_id, COUNT(*) FROM messages GROUP BY topic_id"):
            metadata = topics[topic_id]
            topic_counts[metadata] = topic_counts.get(metadata, 0) + count
            total += count
        for metadata in topics.values():
            topic_counts.setdefault(metadata, 0)
        connection.close()
    information = {
        "version": 5,
        "storage_identifier": "sqlite3",
        "relative_file_paths": relative_file_paths,
        "message_count": total,
        "topics_with_message_count": [
            {
                "topic_metadata": {
                    "name": name,
                    "type": message_type,
                    "serialization_format": serialization,
                    "offered_qos_profiles": qos,
                },
                "message_count": count,
            }
            for (name, message_type, serialization, qos), count
            in sorted(topic_counts.items())
        ],
    }
    (bag / "metadata.yaml").write_text(
        yaml.safe_dump({"rosbag2_bagfile_information": information}, sort_keys=False),
        encoding="utf-8",
    )


def create_fragment(path, topic_id, topic_name, message_type, messages):
    connection = sqlite3.connect(path)
    connection.executescript(
        """
        CREATE TABLE topics(
          id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,
          serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL);
        CREATE TABLE messages(
          id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,
          timestamp INTEGER NOT NULL, data BLOB NOT NULL);
        """
    )
    connection.execute(
        "INSERT INTO topics VALUES (?, ?, ?, 'cdr', 'reliability: best_effort')",
        (topic_id, topic_name, message_type),
    )
    for message_id, (timestamp, payload) in enumerate(messages, 1):
        connection.execute(
            "INSERT INTO messages VALUES (?, ?, ?, ?)",
            (message_id, topic_id, timestamp, payload),
        )
    connection.commit()
    connection.close()


def json_frame_extractor(_message_type, payload):
    return json.loads(payload.decode())


def replace_header_stamps(bag, topic_name, stamps):
    connection = sqlite3.connect(bag / "capture_0.db3")
    topic_id = connection.execute(
        "SELECT id FROM topics WHERE name=?", (topic_name,)
    ).fetchone()[0]
    rows = connection.execute(
        "SELECT id, data FROM messages WHERE topic_id=? ORDER BY id", (topic_id,)
    ).fetchall()
    assert len(rows) == len(stamps)
    for (message_id, payload), stamp in zip(rows, stamps):
        observation = json.loads(payload.decode())
        observation["header_stamp_ns"] = stamp
        connection.execute(
            "UPDATE messages SET data=? WHERE id=?",
            (json.dumps(observation).encode(), message_id),
        )
    connection.commit()
    connection.close()


def replace_tf_messages(bag, timestamps, accepted_indices, edge_timestamps=None):
    connection = sqlite3.connect(bag / "capture_0.db3")
    topic_id = connection.execute(
        "SELECT id FROM topics WHERE name='/tf'"
    ).fetchone()[0]
    connection.execute("DELETE FROM messages WHERE topic_id=?", (topic_id,))
    next_id = connection.execute("SELECT COALESCE(MAX(id), 0) + 1 FROM messages").fetchone()[0]
    for offset, timestamp in enumerate(timestamps):
        edge_timestamp = (edge_timestamps[offset] if edge_timestamps is not None
                          else timestamp)
        edges = ([["camera_init", "body"]] if offset in accepted_indices
                 else [["unrelated_parent", "unrelated_child"]])
        payload = json.dumps({
            "frame_ids": [edge[0] for edge in edges],
            "child_frame_ids": [edge[1] for edge in edges],
            "edges": edges,
            "header_stamp_ns": timestamp,
            "edge_stamps": [[edge[0], edge[1], edge_timestamp] for edge in edges],
        }).encode()
        connection.execute(
            "INSERT INTO messages VALUES (?, ?, ?, ?)",
            (next_id + offset, topic_id, timestamp, payload),
        )
    connection.commit()
    connection.close()
    write_metadata(bag)


@pytest.mark.parametrize("missing", ["odom", "registered", "body", "tf", "tf_static", "depth"])
def test_each_missing_required_input_is_invalid(tmp_path, validator, contract, missing):
    summary = validator.validate_bag(
        create_bag(tmp_path, contract, omit=missing), contract, json_frame_extractor
    )
    assert summary["valid"] is False
    assert missing in summary["missing"]


def test_missing_tf_still_reports_required_edge_group_metrics(
        tmp_path, validator, contract):
    summary = validator.validate_bag(
        create_bag(tmp_path, contract, omit="tf"), contract, json_frame_extractor
    )
    metrics = summary["topics"]["tf"]["edge_groups"]["fast_lio_pose"]
    assert metrics["valid"] is False
    assert metrics["count"] == 0
    assert metrics["reasons"]


def test_complete_observations_are_valid(tmp_path, validator, contract):
    summary = validator.validate_bag(
        create_bag(tmp_path, contract), contract, json_frame_extractor
    )
    assert summary["valid"] is True, summary
    assert summary["duration_s"] == pytest.approx(0.2)
    assert summary["missing"] == []
    assert summary["stale"] == []
    assert summary["time_regressions"] == []
    assert set(summary["topics"]) == {item["id"] for item in contract["inputs"]}
    assert len(summary["bag_sha256"]) == 64
    assert summary["provenance"]["database_files"] == ["capture_0.db3"]


@pytest.mark.parametrize(
    "change,logical,category",
    [
        ("empty", "odom", "missing"),
        ("stale", "registered", "stale"),
        ("regression", "body", "time_regressions"),
        ("wrong_type", "tf", "type_mismatches"),
        ("empty_frame", "depth", "frames"),
    ],
)
def test_bad_observations_fail_closed(tmp_path, validator, contract, change, logical, category):
    summary = validator.validate_bag(
        create_bag(tmp_path, contract, **{change: logical}),
        contract,
        json_frame_extractor,
    )
    assert summary["valid"] is False
    assert logical in summary[category]


def test_frame_mismatch_is_invalid(tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)

    def wrong_frame(message_type, payload):
        result = json_frame_extractor(message_type, payload)
        result["frame_ids"] = ["map"]
        if message_type == "tf2_msgs/msg/TFMessage":
            result["child_frame_ids"] = ["bad_child"]
            result["edges"] = [["map", "bad_child"]]
        return result

    summary = validator.validate_bag(bag, contract, wrong_frame)
    assert summary["valid"] is False
    assert set(summary["frames"]) == {item["id"] for item in contract["inputs"]}


def test_tf_requires_one_exact_parent_child_edge(tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    database = bag / "capture_0.db3"
    connection = sqlite3.connect(database)
    topic_id = connection.execute(
        "SELECT id FROM topics WHERE name='/tf'"
    ).fetchone()[0]
    payload = json.dumps({
        "frame_ids": ["camera_init", "unrelated_parent"],
        "child_frame_ids": ["unrelated_child", "body"],
        "edges": [
            ["camera_init", "unrelated_child"],
            ["unrelated_parent", "body"],
        ],
    }).encode()
    connection.execute("UPDATE messages SET data=? WHERE topic_id=?", (payload, topic_id))
    connection.commit()
    connection.close()
    write_metadata(bag)

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    assert summary["valid"] is False
    assert "tf" in summary["frames"]
    assert "fast_lio_pose" in " ".join(summary["topics"]["tf"]["reasons"])


def test_high_rate_unrelated_tf_cannot_mask_sparse_required_edge(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    replace_tf_messages(
        bag,
        [0, 50_000_000, 100_000_000, 150_000_000, 200_000_000],
        {0},
    )

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    metrics = summary["topics"]["tf"]["edge_groups"]["fast_lio_pose"]
    assert summary["valid"] is False
    assert metrics["count"] == 1
    assert metrics["valid"] is False
    assert "tf" in summary["stale"]


def test_sustained_required_edge_with_unrelated_tf_is_valid(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)

    def add_unrelated_edge(message_type, payload):
        result = json_frame_extractor(message_type, payload)
        if message_type == "tf2_msgs/msg/TFMessage":
            result["edges"].append(["unrelated_parent", "unrelated_child"])
        return result

    summary = validator.validate_bag(bag, contract, add_unrelated_edge)
    metrics = summary["topics"]["tf"]["edge_groups"]["fast_lio_pose"]
    assert summary["valid"] is True, summary
    assert metrics["count"] == 3
    assert metrics["valid"] is True


def test_static_edge_group_enforces_minimum_message_count(
        tmp_path, validator, contract):
    static_tf = next(item for item in contract["inputs"] if item["id"] == "tf_static")
    static_tf["required_edge_groups"][0]["min_count"] = 2
    summary = validator.validate_bag(
        create_bag(tmp_path, contract), contract, json_frame_extractor
    )
    metrics = summary["topics"]["tf_static"]["edge_groups"]["lidar_extrinsic"]
    assert summary["valid"] is False
    assert metrics["count"] == 1
    assert metrics["valid"] is False


@pytest.mark.parametrize(
    "accepted_indices,thresholds,category,reason",
    [
        ({0, 1, 2}, {"max_age_s": 0.15}, "stale", "age at bag end"),
        ({3, 4, 5}, {"min_duration_s": 0.4}, "duration_constraints", "duration"),
        ({0, 1, 5}, {"max_gap_s": 0.2}, "stale", "max gap"),
    ],
)
def test_required_edge_group_enforces_its_own_timing(
        tmp_path, validator, contract, accepted_indices, thresholds, category, reason):
    tf_contract = next(item for item in contract["inputs"] if item["id"] == "tf")
    tf_contract.update(thresholds)
    bag = create_bag(tmp_path, contract)
    replace_tf_messages(
        bag,
        [0, 100_000_000, 200_000_000, 300_000_000, 400_000_000, 500_000_000],
        accepted_indices,
    )

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    metrics = summary["topics"]["tf"]["edge_groups"]["fast_lio_pose"]
    assert summary["valid"] is False
    assert metrics["valid"] is False
    assert reason in " ".join(metrics["reasons"])
    assert "tf" in summary[category]


@pytest.mark.parametrize(
    "header_stamps,thresholds,category,reason",
    [
        ([0, 0, 0], {}, "stale", "non-increasing"),
        ([0, 50_000_000, 100_000_000], {"max_age_s": 0.05}, "stale", "age at bag end"),
        ([0, 200_000_000, 100_000_000], {}, "time_regressions", "timestamp regression"),
    ],
)
def test_dynamic_gate_uses_header_time_not_smooth_recorder_time(
        tmp_path, validator, contract, header_stamps, thresholds, category, reason):
    odom = next(item for item in contract["inputs"] if item["id"] == "odom")
    odom.update(thresholds)
    bag = create_bag(tmp_path, contract)
    replace_header_stamps(bag, "/Odometry", header_stamps)

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    result = summary["topics"]["odom"]
    assert summary["valid"] is False
    assert result["recorder_timing"]["time_regressions"] == 0
    assert reason in " ".join(result["message_timing"]["reasons"])
    assert "odom" in summary[category]


@pytest.mark.parametrize(
    "max_age_s,expected_valid", [(0.05, False), (0.15, True)]
)
def test_header_future_stamp_uses_symmetric_clock_skew_bound(
        tmp_path, validator, contract, max_age_s, expected_valid):
    odom = next(item for item in contract["inputs"] if item["id"] == "odom")
    odom["max_age_s"] = max_age_s
    bag = create_bag(tmp_path, contract)
    replace_header_stamps(
        bag, "/Odometry", [100_000_000, 200_000_000, 300_000_000]
    )
    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    result = summary["topics"]["odom"]
    assert summary["valid"] is expected_valid, summary
    assert result["message_timing"]["age_at_bag_end_s"] == pytest.approx(-0.1)
    if expected_valid:
        assert "odom" not in summary["clock_skew"]
    else:
        assert "odom" in summary["stale"]
        assert "odom" in summary["clock_skew"]
        assert "future/clock-skew" in " ".join(result["message_timing"]["reasons"])


def test_recorder_regression_independently_invalidates_smooth_header_time(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    connection = sqlite3.connect(bag / "capture_0.db3")
    topic_id = connection.execute(
        "SELECT id FROM topics WHERE name='/Odometry'"
    ).fetchone()[0]
    message_ids = [row[0] for row in connection.execute(
        "SELECT id FROM messages WHERE topic_id=? ORDER BY id", (topic_id,)
    )]
    for message_id, timestamp in zip(message_ids, [0, 200_000_000, 100_000_000]):
        connection.execute(
            "UPDATE messages SET timestamp=? WHERE id=?", (timestamp, message_id)
        )
    connection.commit()
    connection.close()

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    result = summary["topics"]["odom"]
    assert summary["valid"] is False
    assert result["recorder_timing"]["time_regressions"] == 1
    assert result["message_timing"]["time_regressions"] == 0
    assert "odom" in summary["recorder_time_regressions"]
    assert "recorder timestamp regression" in " ".join(result["reasons"])


def test_required_tf_edge_gate_uses_transform_header_stamp(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    replace_tf_messages(
        bag, [0, 100_000_000, 200_000_000], {0, 1, 2}, [0, 0, 0]
    )
    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    metrics = summary["topics"]["tf"]["edge_groups"]["fast_lio_pose"]
    assert summary["valid"] is False
    assert metrics["recorder_timing"]["duration_s"] == pytest.approx(0.2)
    assert metrics["message_timing"]["duration_s"] == 0.0
    assert metrics["valid"] is False


def test_required_tf_edge_rejects_future_transform_stamp(
        tmp_path, validator, contract):
    tf_contract = next(item for item in contract["inputs"] if item["id"] == "tf")
    tf_contract["max_age_s"] = 0.05
    bag = create_bag(tmp_path, contract)
    replace_tf_messages(
        bag,
        [0, 100_000_000, 200_000_000],
        {0, 1, 2},
        [100_000_000, 200_000_000, 300_000_000],
    )
    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    metrics = summary["topics"]["tf"]["edge_groups"]["fast_lio_pose"]
    assert summary["valid"] is False
    assert metrics["message_timing"]["age_at_bag_end_s"] == pytest.approx(-0.1)
    assert "tf" in summary["clock_skew"]
    assert "future/clock-skew" in " ".join(metrics["reasons"])


def test_tf_rejects_empty_additional_edge_even_when_required_edge_exists(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)

    def empty_extra_edge(message_type, payload):
        result = json_frame_extractor(message_type, payload)
        if message_type == "tf2_msgs/msg/TFMessage":
            result["edges"].append(["", "unused_child"])
        return result

    summary = validator.validate_bag(bag, contract, empty_extra_edge)
    assert summary["valid"] is False
    assert "tf" in summary["frames"]
    assert "tf_static" in summary["frames"]


def test_ros_tf_extractor_preserves_parent_child_pairs(monkeypatch, validator):
    message = SimpleNamespace(transforms=[
        SimpleNamespace(
            header=SimpleNamespace(
                frame_id="camera_init", stamp=SimpleNamespace(sec=1, nanosec=2)
            ),
            child_frame_id="unrelated_child",
        ),
        SimpleNamespace(
            header=SimpleNamespace(
                frame_id="unrelated_parent", stamp=SimpleNamespace(sec=3, nanosec=4)
            ),
            child_frame_id="body",
        ),
    ])
    serialization = types.ModuleType("rclpy.serialization")
    serialization.deserialize_message = lambda _payload, _type: message
    utilities = types.ModuleType("rosidl_runtime_py.utilities")
    utilities.get_message = lambda _name: object
    monkeypatch.setitem(sys.modules, "rclpy", types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.serialization", serialization)
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py", types.ModuleType("rosidl_runtime_py"))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", utilities)

    extracted = validator.ros_frame_extractor("tf2_msgs/msg/TFMessage", b"cdr")
    assert extracted["edges"] == [
        ["camera_init", "unrelated_child"],
        ["unrelated_parent", "body"],
    ]
    assert extracted["edge_stamps"] == [
        ["camera_init", "unrelated_child", 1_000_000_002],
        ["unrelated_parent", "body", 3_000_000_004],
    ]


def test_ros_header_extractor_returns_nanosecond_stamp(monkeypatch, validator):
    message = SimpleNamespace(header=SimpleNamespace(
        frame_id="camera_init", stamp=SimpleNamespace(sec=12, nanosec=34)
    ))
    serialization = types.ModuleType("rclpy.serialization")
    serialization.deserialize_message = lambda _payload, _type: message
    utilities = types.ModuleType("rosidl_runtime_py.utilities")
    utilities.get_message = lambda _name: object
    monkeypatch.setitem(sys.modules, "rclpy", types.ModuleType("rclpy"))
    monkeypatch.setitem(sys.modules, "rclpy.serialization", serialization)
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py", types.ModuleType("rosidl_runtime_py"))
    monkeypatch.setitem(sys.modules, "rosidl_runtime_py.utilities", utilities)

    extracted = validator.ros_frame_extractor("sensor_msgs/msg/PointCloud2", b"cdr")
    assert extracted["header_stamp_ns"] == 12_000_000_034


@pytest.mark.parametrize("first_failure", ["empty", "stale", "bad_frame"])
def test_later_valid_candidate_wins_over_invalid_earlier_candidate(
        tmp_path, validator, contract, first_failure):
    bag = create_bag(tmp_path, contract)
    database = bag / "capture_0.db3"
    connection = sqlite3.connect(database)
    first_id = connection.execute(
        "SELECT id FROM topics WHERE name='/aligned_depth'"
    ).fetchone()[0]
    if first_failure == "empty":
        connection.execute("DELETE FROM messages WHERE topic_id=?", (first_id,))
    elif first_failure == "stale":
        messages = connection.execute(
            "SELECT id, data FROM messages WHERE topic_id=? ORDER BY id", (first_id,)
        ).fetchall()
        for (message_id, payload), timestamp in zip(
                messages, [0, 100_000_000, 400_000_000]):
            observation = json.loads(payload.decode())
            observation["header_stamp_ns"] = timestamp
            connection.execute(
                "UPDATE messages SET timestamp=?, data=? WHERE id=?",
                (timestamp, json.dumps(observation).encode(), message_id),
            )
    else:
        bad_payload = json.dumps({
            "frame_ids": ["map"], "child_frame_ids": [], "edges": []
        }).encode()
        connection.execute(
            "UPDATE messages SET data=? WHERE topic_id=?", (bad_payload, first_id)
        )

    second_id = 99
    connection.execute(
        "INSERT INTO topics VALUES (?, '/depth_points', 'sensor_msgs/msg/PointCloud2', 'cdr', ?)",
        (second_id, "reliability: best_effort"),
    )
    for message_id, timestamp in enumerate([0, 100_000_000, 200_000_000], 100):
        good_payload = json.dumps({
            "frame_ids": ["d435_depth_optical_frame"],
            "child_frame_ids": [],
            "edges": [],
            "header_stamp_ns": timestamp,
            "edge_stamps": [],
        }).encode()
        connection.execute(
            "INSERT INTO messages VALUES (?, ?, ?, ?)",
            (message_id, second_id, timestamp, good_payload),
        )
    connection.commit()
    connection.close()
    write_metadata(bag)

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    assert summary["valid"] is True, summary
    assert summary["topics"]["depth"]["selected_topic"] == "/depth_points"
    assert len(summary["topics"]["depth"]["candidate_results"]) == 2


def test_one_mismatched_sensor_frame_among_valid_frames_is_invalid(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    database = bag / "capture_0.db3"
    connection = sqlite3.connect(database)
    topic_id = connection.execute(
        "SELECT id FROM topics WHERE name='/cloud_registered'"
    ).fetchone()[0]
    message_id = connection.execute(
        "SELECT id FROM messages WHERE topic_id=? ORDER BY id LIMIT 1", (topic_id,)
    ).fetchone()[0]
    connection.execute(
        "UPDATE messages SET data=? WHERE id=?",
        (json.dumps({"frame_ids": ["map"], "child_frame_ids": []}).encode(), message_id),
    )
    connection.commit()
    connection.close()

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    assert summary["valid"] is False
    assert "registered" in summary["frames"]


def test_input_older_than_bag_end_max_age_is_stale(tmp_path, validator, contract):
    contract["inputs"][0]["max_age_s"] = 0.15
    bag = create_bag(tmp_path, contract)
    database = bag / "capture_0.db3"
    connection = sqlite3.connect(database)
    odom_topic = connection.execute(
        "SELECT id FROM topics WHERE name='/Odometry'"
    ).fetchone()[0]
    connection.execute(
        "UPDATE messages SET timestamp=timestamp+200000000 WHERE topic_id != ?",
        (odom_topic,),
    )
    connection.commit()
    connection.close()

    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    assert summary["valid"] is False
    assert "odom" in summary["stale"]
    assert summary["topics"]["odom"]["age_at_bag_end_s"] == pytest.approx(0.2)


def test_rate_and_duration_constraints_are_enforced(tmp_path, validator, contract):
    contract["inputs"][0]["min_hz"] = 20.0
    contract["inputs"][1]["min_duration_s"] = 0.3
    contract["minimum_bag_duration_s"] = 0.3
    summary = validator.validate_bag(
        create_bag(tmp_path, contract), contract, json_frame_extractor
    )
    assert summary["valid"] is False
    assert "odom" in summary["stale"]
    assert "registered" in summary["duration_constraints"]
    assert "bag" in summary["duration_constraints"]


def test_deserialization_failure_is_not_silently_skipped(tmp_path, validator, contract):
    def unavailable(_message_type, _payload):
        raise RuntimeError("ROS message support unavailable")

    summary = validator.validate_bag(create_bag(tmp_path, contract), contract, unavailable)
    assert summary["valid"] is False
    assert summary["frame_check_errors"]
    assert "ROS message support unavailable" in summary["topics"]["odom"]["reasons"]


def test_one_damaged_candidate_cdr_fails_closed_without_retaining_payload(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    connection = sqlite3.connect(bag / "capture_0.db3")
    topic_id = connection.execute(
        "SELECT id FROM topics WHERE name='/cloud_registered'"
    ).fetchone()[0]
    message_id = connection.execute(
        "SELECT id FROM messages WHERE topic_id=? ORDER BY id LIMIT 1", (topic_id,)
    ).fetchone()[0]
    connection.execute(
        "UPDATE messages SET data=? WHERE id=?", (b"damaged-cdr", message_id)
    )
    connection.commit()
    connection.close()

    def damaged_extractor(message_type, payload):
        if payload == b"damaged-cdr":
            raise RuntimeError("damaged CDR payload")
        return json_frame_extractor(message_type, payload)

    topics, duration, bag_hash, provenance = validator.read_sqlite_observations(
        bag, contract, damaged_extractor
    )
    events = topics[("/cloud_registered", "sensor_msgs/msg/PointCloud2")]["messages"]
    assert set(events[0]) == {
        "recorder_timestamp_ns", "observation", "extraction_error"
    }
    assert events[0]["observation"] is None
    summary = validator.validate_observations(
        topics, duration, bag_hash, provenance, contract
    )
    result = summary["topics"]["registered"]
    assert summary["valid"] is False
    assert "registered" in summary["frame_check_errors"]
    assert "damaged CDR payload" in " ".join(result["reasons"])


def test_foxy_numeric_qos_metadata_is_understood(validator):
    offered = ["- reliability: 1\n  durability: 2\n"]
    assert validator.qos_reasons(
        {"reliability": ["reliable"], "durability": ["volatile"]}, offered
    ) == []
    assert validator.qos_reasons(
        {"durability": ["transient_local"]}, offered
    )


def test_qos_is_fail_closed_and_one_profile_must_satisfy_every_policy(validator):
    required = {"reliability": ["reliable"], "durability": ["volatile"]}
    assert validator.qos_reasons(required, [])
    assert validator.qos_reasons(required, ["not qos metadata"])
    split_across_publishers = [
        "- reliability: reliable\n  durability: transient_local\n"
        "- reliability: best_effort\n  durability: volatile\n"
    ]
    assert validator.qos_reasons(required, split_across_publishers)
    assert validator.qos_reasons(
        required, ["- reliability: reliable\n  durability: volatile\n"]
    ) == []


@pytest.mark.parametrize("bad_value", ["unreliable", "reliable_extra"])
def test_qos_reliability_matching_is_exact(validator, bad_value):
    assert validator.qos_reasons(
        {"reliability": ["reliable"]},
        [f"- reliability: {bad_value}\n"],
    )


def test_qos_durability_matching_is_exact_and_text_enum_is_case_insensitive(validator):
    assert validator.qos_reasons(
        {"durability": ["volatile"]}, ["- durability: nonvolatile\n"]
    )
    offered = [
        "- reliability: RMW_QOS_POLICY_RELIABILITY_RELIABLE  \n"
        "  durability: RMW_QOS_POLICY_DURABILITY_VOLATILE\n"
    ]
    assert validator.qos_reasons(
        {"reliability": ["reliable"], "durability": ["volatile"]}, offered
    ) == []


def test_cli_emits_exactly_one_json_line_and_nonzero_for_invalid_bag(tmp_path, contract):
    bag = create_bag(tmp_path, contract, omit="depth")
    config = tmp_path / "contract.json"
    config.write_text(json.dumps(contract), encoding="utf-8")
    process = subprocess.run(
        [sys.executable, str(VALIDATOR), "--config", str(config), "--bag", str(bag)],
        text=True,
        capture_output=True,
        check=False,
    )
    assert process.returncode != 0
    assert process.stderr == ""
    lines = process.stdout.splitlines()
    assert len(lines) == 1
    summary = json.loads(lines[0])
    assert summary["valid"] is False


def test_repository_contract_lists_all_required_sources_and_partial_capture_warning():
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    ids = {item["id"] for item in config["inputs"]}
    assert ids == {"fast_lio_odom", "cloud_registered", "cloud_registered_body", "tf", "tf_static", "d435_depth"}
    depth = next(item for item in config["inputs"] if item["id"] == "d435_depth")
    assert {candidate["type"] for candidate in depth["candidates"]} == {
        "sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2"
    }
    assert "stationary raw MID360-only bag" in config["partial_capture_warning"]
    assert "cannot pass" in config["partial_capture_warning"]
    assert config["require_verified_metadata"] is True
    dynamic_tf = next(item for item in config["inputs"] if item["id"] == "tf")
    assert dynamic_tf["required_edge_groups"] == [{
        "id": "fast_lio_pose", "alternatives": [["camera_init", "body"]]
    }]
    static_tf = next(item for item in config["inputs"] if item["id"] == "tf_static")
    assert {group["id"] for group in static_tf["required_edge_groups"]} == {
        "lidar_extrinsic", "d435_extrinsic"
    }
    assert static_tf["allow_additional_edges"] is True
    for item in config["inputs"]:
        assert item["candidates"]
        assert item.get("static") or (
            item["min_hz"] > 0 and item["max_gap_s"] > 0 and item["max_age_s"] > 0
        )
        assert (item.get("frame_ids") or item.get("child_frame_ids")
                or item.get("required_edge_groups"))


def test_reader_streams_only_exact_candidates_and_retains_no_cdr(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    database = bag / "capture_0.db3"
    connection = sqlite3.connect(database)
    connection.execute(
        "INSERT INTO topics VALUES (999, '/unrelated/huge', 'custom/msg/Huge', 'cdr', '')"
    )
    large_blob = b"unrelated" * 1024 * 1024
    connection.execute(
        "INSERT INTO messages VALUES (999, 999, 123, ?)", (large_blob,)
    )
    connection.commit()
    connection.close()
    write_metadata(bag)
    extracted_sizes = []

    def tracking_extractor(message_type, payload):
        assert message_type != "custom/msg/Huge"
        extracted_sizes.append(len(payload))
        return json_frame_extractor(message_type, payload)

    topics, _, _, _ = validator.read_sqlite_observations(
        bag, contract, tracking_extractor
    )

    def contains_raw(value):
        if isinstance(value, (bytes, bytearray, memoryview)):
            return True
        if isinstance(value, dict):
            return any(contains_raw(item) for item in value.values())
        if isinstance(value, (list, tuple, set)):
            return any(contains_raw(item) for item in value)
        return False

    assert extracted_sizes
    assert max(extracted_sizes) < len(large_blob)
    assert contains_raw(topics) is False


def test_metadata_orders_numeric_fragments_and_merges_distinct_topic_ids(
        tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    original = bag / "capture_0.db3"
    original.rename(bag / "capture_2.db3")
    payload = json.dumps({
        "frame_ids": ["camera_init"], "child_frame_ids": ["body"], "edges": [],
        "header_stamp_ns": 300_000_000, "edge_stamps": [],
    }).encode()
    create_fragment(
        bag / "capture_10.db3", 77, "/Odometry", "nav_msgs/msg/Odometry",
        [(300_000_000, payload)],
    )
    write_metadata(bag, ["capture_2.db3", "capture_10.db3"])
    topics, _, _, provenance = validator.read_sqlite_observations(
        bag, contract, json_frame_extractor
    )
    assert provenance["database_files"] == ["capture_2.db3", "capture_10.db3"]
    assert provenance["metadata_verified"] is True
    assert len(topics[("/Odometry", "nav_msgs/msg/Odometry")]["messages"]) == 4
    with pytest.raises(ValueError, match="single .db3|multi-fragment"):
        validator.read_sqlite_observations(
            bag / "capture_2.db3", contract, json_frame_extractor
        )

    (bag / "metadata.yaml").unlink()
    _, _, _, degraded = validator.read_sqlite_observations(
        bag, contract, json_frame_extractor
    )
    assert degraded["database_files"] == ["capture_2.db3", "capture_10.db3"]
    assert degraded["metadata_verified"] is False
    assert degraded["metadata_degraded"] is True


def test_representative_contract_rejects_metadata_degraded_fallback(
        tmp_path, validator, contract):
    contract["require_verified_metadata"] = True
    bag = create_bag(tmp_path, contract)
    (bag / "metadata.yaml").unlink()
    summary = validator.validate_bag(bag, contract, json_frame_extractor)
    assert summary["valid"] is False
    assert summary["provenance_constraints"] == ["metadata"]
    assert summary["provenance"]["metadata_verified"] is False


@pytest.mark.parametrize("problem", ["missing", "extra", "aggregate_count", "topic_count"])
def test_metadata_fragment_and_count_mismatches_fail_closed(
        tmp_path, validator, contract, problem):
    bag = create_bag(tmp_path, contract)
    metadata_path = bag / "metadata.yaml"
    metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    information = metadata["rosbag2_bagfile_information"]
    if problem == "missing":
        information["relative_file_paths"].append("missing.db3")
    elif problem == "extra":
        create_fragment(
            bag / "extra.db3", 1, "/extra", "std_msgs/msg/String", []
        )
    elif problem == "aggregate_count":
        information["message_count"] += 1
    else:
        information["topics_with_message_count"][0]["message_count"] += 1
    metadata_path.write_text(yaml.safe_dump(metadata, sort_keys=False), encoding="utf-8")

    with pytest.raises(ValueError, match="missing|extra|message count"):
        validator.read_sqlite_observations(bag, contract, json_frame_extractor)


@pytest.mark.parametrize(
    "paths", [["../escape.db3"], ["capture_0.db3", "capture_0.db3"], ["/abs.db3"]]
)
def test_metadata_rejects_unsafe_or_duplicate_fragment_paths(
        tmp_path, validator, contract, paths):
    bag = create_bag(tmp_path, contract)
    metadata_path = bag / "metadata.yaml"
    metadata = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    metadata["rosbag2_bagfile_information"]["relative_file_paths"] = paths
    metadata_path.write_text(yaml.safe_dump(metadata, sort_keys=False), encoding="utf-8")
    with pytest.raises(ValueError, match="path|duplicate|absolute|traversal"):
        validator.read_sqlite_observations(bag, contract, json_frame_extractor)


def test_corrupted_sqlite_fails_closed(tmp_path, validator, contract):
    bag = create_bag(tmp_path, contract)
    (bag / "capture_0.db3").write_bytes(b"not a sqlite database")
    with pytest.raises(ValueError, match="SQLite|database"):
        validator.read_sqlite_observations(bag, contract, json_frame_extractor)

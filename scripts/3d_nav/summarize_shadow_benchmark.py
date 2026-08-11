#!/usr/bin/env python3
"""Summarize three bound planner-only shadow benchmark runs."""

import argparse
import csv
import hashlib
import json
import math
import uuid
from datetime import datetime
from pathlib import Path


REQUIRED_RUN_IDS = [1, 2, 3]
MIN_SAMPLES_PER_RUN = 30
MAX_PLANNING_P95_MS = 200.0
PROCESS_KEYS = {"scan_planner", "bag_play", "initial_path", "metrics_collector"}
STATUS_KEYS = {
    "scan_planner", "bag_play", "initial_path", "topic_collector",
    "tegrastats", "metrics_join", "planning_telemetry",
}
COLUMNS = [
    "run_id", "sample_index", "cycle_id", "monotonic_elapsed_s",
    "resource_monotonic_elapsed_s", "topic_monotonic_elapsed_s",
    "event_monotonic_elapsed_s", "resource_topic_skew_s", "resource_event_skew_s",
    "cpu_percent", "gpu_percent",
    "ram_used_mb", "temperature_c", "input_rate_hz", "output_rate_hz",
    "post_plan_delivery_latency_ms", "input_max_gap_s", "input_drop_count",
    "input_drop_observed", "backlog_observed", "backlog_detected", "oom_detected",
]
EVENT_COLUMNS = [
    "run_id", "cycle_id", "monotonic_elapsed_s", "window", "producer",
    "planning_duration_ms", "deadline_miss", "outcome"
]
PLANNING_OUTCOMES = {"success", "failure", "emergency_stop"}
FLOAT_COLUMNS = COLUMNS[3:17]
FLAG_COLUMNS = [
    "input_drop_observed", "backlog_observed", "backlog_detected", "oom_detected"
]
PROVENANCE_KEYS = {
    "runner_sha256", "summarizer_sha256", "launch_source_sha256",
    "launch_install_sha256", "planner_config_sha256", "scan_source_commit",
    "planner_config_install_sha256",
    "scan_install_tree_sha256", "workspace_commit", "workspace_dirty",
    "workspace_mode", "source_archive_sha256", "source_sidecar_sha256",
    "versions_lock_sha256", "build_manifest_sha256", "ros_domain_id",
    "bag_validator_sha256", "publisher_sha256", "bag_contract_sha256",
    "scan_install_prefix", "rmw_implementation", "command",
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def valid_digest(value):
    return (
        isinstance(value, str)
        and len(value) == 64
        and all(character in "0123456789abcdef" for character in value)
    )


def canonical_sha(value):
    return hashlib.sha256(
        json.dumps(value, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()


def validated_runtime_contract(manifest, errors):
    window = manifest.get("window")
    required_window = {
        "clock", "warmup_s", "steady_s", "cooldown_s", "steady_start_s",
        "steady_end_s", "total_duration_s", "coverage_tolerance_s",
        "join_max_skew_s",
    }
    if not isinstance(window, dict) or set(window) != required_window:
        errors.append("input manifest window schema is invalid")
        return {}, {}, None
    numeric_window = [key for key in required_window if key != "clock"]
    if window.get("clock") != "runner_monotonic" or any(
        type(window.get(key)) not in (int, float)
        or not math.isfinite(float(window[key])) or float(window[key]) < 0
        for key in numeric_window
    ):
        errors.append("input manifest monotonic window values are invalid")
    else:
        if window["steady_s"] < 30.0:
            errors.append("input manifest steady duration is below 30 seconds")
        expected_start = window["warmup_s"]
        expected_end = expected_start + window["steady_s"]
        expected_total = expected_end + window["cooldown_s"]
        if not all((
            math.isclose(window["steady_start_s"], expected_start, abs_tol=1e-9),
            math.isclose(window["steady_end_s"], expected_end, abs_tol=1e-9),
            math.isclose(window["total_duration_s"], expected_total, abs_tol=1e-9),
            0 < window["coverage_tolerance_s"] <= 1.0,
            0 < window["join_max_skew_s"] <= 0.25,
        )):
            errors.append("input manifest warmup/steady/cooldown boundaries are inconsistent")
    rates = manifest.get("rates")
    if not isinstance(rates, dict) or set(rates) != {
        "bag_play_rate", "input_min_hz", "input_max_gap_s", "output_min_hz"
    } or any(
        type(value) not in (int, float) or not math.isfinite(float(value)) or value <= 0
        for value in rates.values()
    ):
        errors.append("input manifest bag rate contract is invalid")
        rates = {}
    elif rates != {
        "bag_play_rate": 1.0, "input_min_hz": 5.0,
        "input_max_gap_s": 0.5, "output_min_hz": 0.1,
    }:
        errors.append("input manifest bag play/rate/gap contract was rebound")
    provenance = manifest.get("provenance")
    if not isinstance(provenance, dict) or set(provenance) != PROVENANCE_KEYS:
        errors.append("input manifest provenance schema is incomplete")
        return window, rates, None
    digest_keys = {
        "runner_sha256", "summarizer_sha256", "launch_source_sha256",
        "launch_install_sha256", "planner_config_sha256", "scan_install_tree_sha256",
        "planner_config_install_sha256",
        "source_archive_sha256", "source_sidecar_sha256", "versions_lock_sha256",
        "build_manifest_sha256", "bag_validator_sha256", "publisher_sha256",
        "bag_contract_sha256",
    }
    if any(not valid_digest(provenance.get(key)) for key in digest_keys):
        errors.append("input manifest provenance contains invalid artifact SHA-256")
    if not (
        isinstance(provenance.get("scan_source_commit"), str)
        and len(provenance["scan_source_commit"]) == 40
        and isinstance(provenance.get("workspace_commit"), str)
        and len(provenance["workspace_commit"]) == 40
        and provenance.get("workspace_dirty") is False
        and provenance.get("workspace_mode") in ("archive", "git-clean")
        and type(provenance.get("ros_domain_id")) is int
        and 1 <= provenance["ros_domain_id"] <= 232
        and isinstance(provenance.get("rmw_implementation"), str)
        and provenance["rmw_implementation"]
        and isinstance(provenance.get("scan_install_prefix"), str)
        and Path(provenance["scan_install_prefix"]).is_absolute()
        and isinstance(provenance.get("command"), list)
        and all(isinstance(item, str) and item for item in provenance["command"])
    ):
        errors.append("input manifest runtime provenance is invalid or dirty")
    if provenance.get("scan_source_commit") != "103bce48bd9de783511d20e286c5e6299b79e47a":
        errors.append("input manifest SCAN commit differs from versions.lock pin")
    if provenance.get("launch_source_sha256") != provenance.get("launch_install_sha256"):
        errors.append("source/install launch hashes differ")
    if provenance.get("planner_config_sha256") != provenance.get("planner_config_install_sha256"):
        errors.append("source/install config hashes differ")
    command = provenance.get("command", [])
    if not (
        len(command) == 15
        and command[0] == "run_shadow_benchmark.sh"
        and command[1] == "--bag"
        and Path(command[2]).is_absolute()
        and command[3:5] == ["--run-id", "<1|2|3>"]
        and command[5] == "--benchmark-dir"
        and Path(command[6]).is_absolute()
        and command[7] == "--duration-s"
        and command[9] == "--scan-install-prefix"
        and Path(command[10]).is_absolute()
        and command[10] == provenance.get("scan_install_prefix")
        and command[11] == "--build-manifest"
        and Path(command[12]).is_absolute()
        and command[13] == "--source-provenance"
        and Path(command[14]).is_absolute()
    ):
        errors.append("input manifest complete command template is invalid")
    else:
        try:
            command_duration = float(command[8])
        except ValueError:
            command_duration = -1
        if not math.isclose(command_duration, window.get("steady_s", -2), abs_tol=1e-9):
            errors.append("input manifest command duration differs from steady window")
    return window, rates, canonical_sha(provenance)


def bound_file(directory, binding, label):
    if not isinstance(binding, dict):
        raise ValueError(f"{label} binding is required")
    name = binding.get("file")
    expected = binding.get("sha256")
    if not isinstance(name, str) or Path(name).name != name or not valid_digest(expected):
        raise ValueError(f"{label} binding must contain a local filename and SHA-256")
    path = directory / name
    if path.is_symlink():
        raise ValueError(f"{label} must not be a symlink")
    try:
        resolved = path.resolve(strict=True)
        artifact_directory = directory.resolve(strict=True)
    except OSError as error:
        raise ValueError(f"{label} file is missing") from error
    if resolved.parent != artifact_directory or not resolved.is_file():
        raise ValueError(f"{label} must be a direct regular file")
    if sha256(resolved) != expected:
        raise ValueError(f"{label} SHA-256 does not match")
    return resolved


def load_json(path, label):
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError) as error:
        raise ValueError(f"{label} JSON is invalid: {error}") from error
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be a JSON object")
    return value


def percentile(values, fraction):
    ordered = sorted(values)
    if not ordered:
        raise ValueError("percentile requires at least one value")
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def metric_stats(values):
    return {
        "mean": sum(values) / len(values),
        "min": min(values),
        "max": max(values),
    }


def latency_stats(values):
    return {
        "p50": percentile(values, 0.50),
        "p95": percentile(values, 0.95),
        "p99": percentile(values, 0.99),
        "max": max(values),
    }


def normalized_observation_digest(metrics_path, events_path):
    normalized = {}
    for label, path in (("metrics", metrics_path), ("events", events_path)):
        with path.open(newline="", encoding="utf-8") as stream:
            normalized[label] = [
                {key: value for key, value in row.items() if key != "run_id"}
                for row in csv.DictReader(stream)
            ]
    return canonical_sha(normalized)


def parse_utc(value, label):
    if not isinstance(value, str) or not value.endswith("Z"):
        raise ValueError(f"{label} must be UTC with Z suffix")
    try:
        return datetime.fromisoformat(value[:-1] + "+00:00")
    except ValueError as error:
        raise ValueError(f"{label} is invalid") from error


def parse_integer(text, label):
    try:
        value = int(text)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{label} must be an integer") from error
    if str(value) != str(text).strip():
        raise ValueError(f"{label} must be an integer")
    return value


def parse_metrics(path, run_id, window, rates):
    errors = []
    rows = []
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != COLUMNS:
            return [], [f"run {run_id} CSV schema does not exactly match"]
        for line_number, raw in enumerate(reader, 2):
            try:
                if None in raw or any(raw.get(name) is None for name in COLUMNS):
                    raise ValueError("CSV row has missing or extra cells")
                row_run_id = parse_integer(raw["run_id"], "run_id")
                sample_index = parse_integer(raw["sample_index"], "sample_index")
                cycle_id = parse_integer(raw["cycle_id"], "cycle_id")
                input_drop_count = parse_integer(raw["input_drop_count"], "input_drop_count")
                values = {name: float(raw[name]) for name in FLOAT_COLUMNS}
                if not all(math.isfinite(value) for value in values.values()):
                    raise ValueError("numeric samples must be finite")
                flags = {name: parse_integer(raw[name], name) for name in FLAG_COLUMNS}
                if any(value not in (0, 1) for value in flags.values()):
                    raise ValueError("health flags must be 0 or 1")
                if row_run_id != run_id:
                    raise ValueError("row run_id does not match run manifest")
                if sample_index < 0 or cycle_id < 0 or input_drop_count < 0:
                    raise ValueError("sample/cycle/drop counters must be nonnegative")
                start, end = window["steady_start_s"], window["steady_end_s"]
                timed = [values[name] for name in (
                    "monotonic_elapsed_s", "resource_monotonic_elapsed_s",
                    "topic_monotonic_elapsed_s", "event_monotonic_elapsed_s",
                )]
                if any(value < start - 1e-9 or value > end + 1e-9 for value in timed):
                    raise ValueError("timestamp is outside steady window")
                actual_rt = abs(
                    values["resource_monotonic_elapsed_s"]
                    - values["topic_monotonic_elapsed_s"]
                )
                actual_re = abs(
                    values["resource_monotonic_elapsed_s"]
                    - values["event_monotonic_elapsed_s"]
                )
                if not math.isclose(values["resource_topic_skew_s"], actual_rt, abs_tol=1e-9):
                    raise ValueError("resource/topic skew declaration mismatch")
                if not math.isclose(values["resource_event_skew_s"], actual_re, abs_tol=1e-9):
                    raise ValueError("resource/event skew declaration mismatch")
                if max(actual_rt, actual_re) > window["join_max_skew_s"]:
                    raise ValueError("join skew exceeds fixed maximum")
                if not 0 <= values["cpu_percent"] <= 100:
                    raise ValueError("cpu_percent must be within [0,100]")
                if not 0 <= values["gpu_percent"] <= 100:
                    raise ValueError("gpu_percent must be within [0,100]")
                for name in (
                    "ram_used_mb", "temperature_c", "input_rate_hz",
                    "output_rate_hz", "post_plan_delivery_latency_ms",
                    "input_max_gap_s",
                ):
                    if values[name] < 0:
                        raise ValueError(f"{name} must be nonnegative")
                if values["input_rate_hz"] < rates["input_min_hz"]:
                    raise ValueError("input rate is below bag contract minimum")
                if values["output_rate_hz"] < rates["output_min_hz"]:
                    raise ValueError("output rate is below fixed minimum")
                if values["input_max_gap_s"] > rates["input_max_gap_s"]:
                    raise ValueError("input max gap exceeds bag contract")
                if input_drop_count:
                    raise ValueError("input drops detected")
                if flags["input_drop_observed"] != 1:
                    raise ValueError("input drop observation is unknown")
                if flags["backlog_observed"] != 1:
                    raise ValueError("backlog observation is unknown")
                rows.append({
                    "run_id": row_run_id,
                    "sample_index": sample_index,
                    "cycle_id": cycle_id,
                    "input_drop_count": input_drop_count,
                    **values,
                    **flags,
                })
            except (TypeError, ValueError) as error:
                errors.append(f"run {run_id} CSV line {line_number}: finite data required: {error}")
    if len(rows) < MIN_SAMPLES_PER_RUN:
        errors.append(
            f"run {run_id} sample count {len(rows)} is below {MIN_SAMPLES_PER_RUN}"
        )
    if rows:
        indexes = [row["sample_index"] for row in rows]
        if indexes != list(range(len(rows))):
            errors.append(f"run {run_id} sample indexes must be unique and sequential")
        for name in (
            "monotonic_elapsed_s", "resource_monotonic_elapsed_s",
            "topic_monotonic_elapsed_s", "event_monotonic_elapsed_s",
        ):
            timed_values = [row[name] for row in rows]
            if any(
                right <= left for left, right in zip(timed_values, timed_values[1:])
            ):
                errors.append(
                    f"run {run_id} {name} contains duplicate or regression"
                )
        elapsed = [row["monotonic_elapsed_s"] for row in rows]
        tolerance = window["coverage_tolerance_s"]
        if elapsed[0] > window["steady_start_s"] + tolerance \
                or elapsed[-1] < window["steady_end_s"] - tolerance:
            errors.append(f"run {run_id} steady window coverage is incomplete")
    return rows, errors


def parse_planning_events(path, run_id, window):
    errors = []
    events = []
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != EVENT_COLUMNS:
            return [], [f"run {run_id} planning event CSV schema does not exactly match"]
        for line_number, raw in enumerate(reader, 2):
            try:
                if None in raw or any(raw.get(name) is None for name in EVENT_COLUMNS):
                    raise ValueError("planning event row has missing or extra cells")
                row_run_id = parse_integer(raw["run_id"], "run_id")
                cycle_id = parse_integer(raw["cycle_id"], "cycle_id")
                elapsed = float(raw["monotonic_elapsed_s"])
                duration = float(raw["planning_duration_ms"])
                deadline = parse_integer(raw["deadline_miss"], "deadline_miss")
                outcome = raw["outcome"]
                if not math.isfinite(duration) or not math.isfinite(elapsed):
                    raise ValueError("planning duration/timestamp must be finite")
                if row_run_id != run_id:
                    raise ValueError("event run_id does not match run manifest")
                if cycle_id < 0 or duration < 0:
                    raise ValueError("cycle_id and planning duration must be nonnegative")
                if deadline not in (0, 1):
                    raise ValueError("deadline_miss must be 0 or 1")
                if deadline != int(duration > MAX_PLANNING_P95_MS):
                    raise ValueError("deadline_miss does not match planning duration")
                if outcome not in PLANNING_OUTCOMES:
                    raise ValueError("outcome must be success, failure, or emergency_stop")
                if raw["window"] != "steady":
                    raise ValueError("planning event window must be steady")
                if raw["producer"] != "scan_structured_planning_telemetry_v1":
                    raise ValueError("planning event producer is not trusted")
                if not (
                    window["steady_start_s"] - 1e-9
                    <= elapsed
                    <= window["steady_end_s"] + 1e-9
                ):
                    raise ValueError("planning event timestamp is outside steady window")
                events.append({
                    "run_id": row_run_id,
                    "cycle_id": cycle_id,
                    "monotonic_elapsed_s": elapsed,
                    "window": raw["window"],
                    "producer": raw["producer"],
                    "planning_duration_ms": duration,
                    "deadline_miss": deadline,
                    "outcome": outcome,
                })
            except (TypeError, ValueError) as error:
                errors.append(
                    f"run {run_id} planning event line {line_number}: "
                    f"finite structured data required: {error}"
                )
    if len(events) < MIN_SAMPLES_PER_RUN:
        errors.append(
            f"run {run_id} planning event count {len(events)} is below "
            f"{MIN_SAMPLES_PER_RUN}"
        )
    if events:
        cycle_ids = [event["cycle_id"] for event in events]
        if cycle_ids != list(range(len(events))):
            errors.append(f"run {run_id} cycle IDs must be unique and sequential")
        elapsed = [event["monotonic_elapsed_s"] for event in events]
        if any(right <= left for left, right in zip(elapsed, elapsed[1:])):
            errors.append(f"run {run_id} event monotonic timestamps contain regression")
        tolerance = window["coverage_tolerance_s"]
        if elapsed[0] > window["steady_start_s"] + tolerance \
                or elapsed[-1] < window["steady_end_s"] - tolerance:
            errors.append(f"run {run_id} planning event steady coverage is incomplete")
    return events, errors


def validate_input_manifest(root, errors):
    input_path = root / "input_manifest.json"
    if input_path.is_symlink() or not input_path.is_file():
        raise ValueError("input manifest must be a regular non-symlink file")
    input_sha = sha256(input_path)
    for run_dir in root.iterdir():
        if not run_dir.name.startswith("run-"):
            continue
        run_manifest_path = run_dir / "run_manifest.json"
        run_manifest = load_json(run_manifest_path, f"{run_dir.name} run manifest")
        if run_manifest.get("input_manifest_sha256") != input_sha:
            raise ValueError("input manifest SHA-256 does not match run binding")
    manifest = load_json(input_path, "input manifest")
    fixed = {
        "schema_version": 2,
        "required_run_ids": REQUIRED_RUN_IDS,
        "min_samples_per_run": MIN_SAMPLES_PER_RUN,
        "max_planning_p95_ms": MAX_PLANNING_P95_MS,
        "planning_duration_source": "structured-scan-event",
        "planning_event_schema": EVENT_COLUMNS,
        "post_plan_delivery_metric_is_gate": False,
        "mode": "planner-only-shadow",
        "pct_in_steady_state": False,
    }
    for key, expected in fixed.items():
        if manifest.get(key) != expected:
            errors.append(f"input manifest {key} does not match the fixed benchmark contract")
    if (
        not isinstance(manifest.get("bag_path"), str)
        or not Path(manifest["bag_path"]).is_absolute()
        or not valid_digest(manifest.get("bag_contract_sha256"))
        or not valid_digest(manifest.get("bag_validator_sha256"))
    ):
        errors.append("input manifest bag path/contract/validator provenance is invalid")
    window, rates, provenance_sha = validated_runtime_contract(manifest, errors)
    validation_path = bound_file(
        root, manifest.get("bag_validation"), "bag validation"
    )
    validation = load_json(validation_path, "bag validation")
    if validation.get("valid") is not True:
        errors.append("benchmark requires a validated bag")
    if validation.get("provenance", {}).get("metadata_verified") is not True:
        errors.append("validated bag metadata provenance is not verified")
    if validation.get("provenance", {}).get("bag_path") != manifest.get("bag_path"):
        errors.append("validated bag path does not match input manifest")
    bag_sha = validation.get("bag_sha256")
    if not valid_digest(bag_sha) or manifest.get("bag_sha256") != bag_sha:
        errors.append("validated bag SHA-256 does not match input manifest")
    return input_sha, manifest, window, rates, provenance_sha


def summarize_run(
    run_dir, input_sha, window, rates, provenance_sha, command_template,
    bag_sha, ros_domain_id,
):
    errors = []
    if run_dir.is_symlink() or not run_dir.is_dir():
        raise ValueError(f"{run_dir.name} must be a regular directory")
    manifest_path = run_dir / "run_manifest.json"
    if manifest_path.is_symlink() or not manifest_path.is_file():
        raise ValueError(f"{run_dir.name} run manifest is missing or a symlink")
    manifest = load_json(manifest_path, f"{run_dir.name} run manifest")
    run_id = manifest.get("run_id")
    if manifest.get("schema_version") != 2 or type(run_id) is not int:
        errors.append(f"{run_dir.name} run manifest schema or run_id is invalid")
        run_id = -1
    if run_dir.name != f"run-{run_id}":
        errors.append(f"run {run_id} does not match directory {run_dir.name}")
    if manifest.get("input_manifest_sha256") != input_sha:
        errors.append(f"run {run_id} input manifest SHA-256 does not match")
    if manifest.get("window") != window:
        errors.append(f"run {run_id} window does not match fixed input")
    if manifest.get("provenance_sha256") != provenance_sha:
        errors.append(f"run {run_id} provenance does not match fixed input")
    expected_command = list(command_template)
    if len(expected_command) == 15:
        expected_command[4] = str(run_id)
    if manifest.get("command") != expected_command:
        errors.append(f"run {run_id} complete command does not match fixed template")
    try:
        run_uuid = str(uuid.UUID(manifest.get("run_instance_uuid", ""), version=4))
        if run_uuid != manifest.get("run_instance_uuid"):
            raise ValueError("run UUID is not canonical UUID4")
        started_utc = parse_utc(manifest.get("started_utc"), "started_utc")
        finished_utc = parse_utc(manifest.get("finished_utc"), "finished_utc")
        started_mono = manifest.get("started_monotonic_ns")
        finished_mono = manifest.get("finished_monotonic_ns")
        if (
            finished_utc <= started_utc
            or type(started_mono) is not int or type(finished_mono) is not int
            or finished_mono <= started_mono
            or (finished_mono - started_mono) / 1e9 < window["total_duration_s"]
        ):
            raise ValueError("run start/finish evidence is invalid or too short")
        playback = manifest.get("playback_identity")
        if (
            not isinstance(playback, dict)
            or set(playback) != {"pid", "bag_sha256", "ros_domain_id"}
            or type(playback["pid"]) is not int or playback["pid"] <= 0
            or playback["bag_sha256"] != bag_sha
            or playback["ros_domain_id"] != ros_domain_id
        ):
            raise ValueError("playback identity is invalid")
    except (TypeError, ValueError) as error:
        errors.append(f"run {run_id} instance/time/playback provenance: {error}")
        run_uuid, started_utc, finished_utc = None, None, None
        started_mono, finished_mono, playback = None, None, None
    metrics_path = events_path = None
    metrics_clean = events_clean = False
    try:
        metrics_path = bound_file(run_dir, manifest.get("metrics"), f"run {run_id} metrics")
        rows, csv_errors = parse_metrics(metrics_path, run_id, window, rates)
        errors.extend(csv_errors)
        metrics_clean = not csv_errors
    except ValueError as error:
        rows = []
        errors.append(str(error))
    try:
        events_path = bound_file(
            run_dir, manifest.get("planning_events"), f"run {run_id} planning events"
        )
        events, event_errors = parse_planning_events(events_path, run_id, window)
        errors.extend(event_errors)
        events_clean = not event_errors
    except ValueError as error:
        events = []
        errors.append(str(error))
    if metrics_clean and events_clean:
        observed_digest = normalized_observation_digest(metrics_path, events_path)
        if manifest.get("observation_digest") != observed_digest:
            errors.append(f"run {run_id} normalized observation digest does not match")
    else:
        observed_digest = None
    if rows and events:
        row_cycles = [row["cycle_id"] for row in rows]
        event_cycles = [event["cycle_id"] for event in events]
        if row_cycles != event_cycles or len(set(row_cycles)) != len(row_cycles):
            errors.append(f"run {run_id} resource/topic/event join is not one-to-one")
        else:
            for row, event in zip(rows, events):
                if not math.isclose(
                    row["event_monotonic_elapsed_s"],
                    event["monotonic_elapsed_s"], abs_tol=1e-9
                ):
                    errors.append(f"run {run_id} joined event timestamp mismatch")
                    break
    try:
        before_path = bound_file(
            run_dir, manifest.get("bag_snapshot_before"), f"run {run_id} bag snapshot before"
        )
        after_path = bound_file(
            run_dir, manifest.get("bag_snapshot_after"), f"run {run_id} bag snapshot after"
        )
        before_snapshot = json.loads(before_path.read_text(encoding="utf-8"))
        after_snapshot = json.loads(after_path.read_text(encoding="utf-8"))
        if before_snapshot != after_snapshot:
            raise ValueError("bag files changed during replay")
        if not isinstance(before_snapshot, list) or not before_snapshot:
            raise ValueError("bag snapshot must be a nonempty file list")
        for item in before_snapshot:
            if (
                not isinstance(item, dict)
                or set(item) != {"path", "size", "sha256"}
                or not isinstance(item["path"], str) or not item["path"]
                or type(item["size"]) is not int or item["size"] < 0
                or not valid_digest(item["sha256"])
            ):
                raise ValueError("bag snapshot file identity is invalid")
    except (OSError, ValueError, json.JSONDecodeError) as error:
        errors.append(f"run {run_id} bag pre/post evidence: {error}")
    exits = manifest.get("process_exit_codes")
    if (
        not isinstance(exits, dict)
        or set(exits) != PROCESS_KEYS
        or any(type(code) is not int for code in exits.values())
    ):
        errors.append(f"run {run_id} process exit codes are incomplete")
        exits = {}
    elif any(code != 0 for code in exits.values()):
        errors.append(f"run {run_id} process exit code is nonzero")
    statuses = manifest.get("process_statuses")
    if not isinstance(statuses, dict) or set(statuses) != STATUS_KEYS:
        errors.append(f"run {run_id} raw/normalized process statuses are incomplete")
        statuses = {}
    else:
        for name, status in statuses.items():
            if (
                not isinstance(status, dict)
                or set(status) != {"raw", "normalized"}
                or type(status["raw"]) is not int
                or type(status["normalized"]) is not int
            ):
                errors.append(f"run {run_id} {name} process status is invalid")
                continue
            if status["normalized"] != 0:
                errors.append(f"run {run_id} {name} normalized process status is nonzero")
            allowed_raw = {
                "scan_planner": {0, 130, 143},
                "bag_play": {0, 124},
            }.get(name, {0})
            expected_normalized = 0 if status["raw"] in allowed_raw else 1
            if status["normalized"] != expected_normalized:
                errors.append(f"run {run_id} {name} raw/normalized mapping is invalid")
        legacy_map = {
            "scan_planner": "scan_planner", "bag_play": "bag_play",
            "initial_path": "initial_path", "metrics_collector": "metrics_join",
        }
        if exits and any(
            exits[legacy] != statuses[target]["normalized"]
            for legacy, target in legacy_map.items()
        ):
            errors.append(f"run {run_id} process status views disagree")
    values = lambda name: [row[name] for row in rows]
    event_values = lambda name: [event[name] for event in events]
    deadline_misses = sum(event_values("deadline_miss")) if events else 0
    outcome_counts = {
        outcome: sum(event.get("outcome") == outcome for event in events)
        for outcome in sorted(PLANNING_OUTCOMES)
    }
    oom = any(values("oom_detected")) if rows else False
    backlog = any(values("backlog_detected")) if rows else False
    drop_observed = bool(rows) and all(values("input_drop_observed"))
    backlog_observed = bool(rows) and all(values("backlog_observed"))
    input_drops = sum(row["input_drop_count"] for row in rows)
    if deadline_misses:
        errors.append(f"run {run_id} deadline misses: {deadline_misses}")
    if outcome_counts["failure"] or outcome_counts["emergency_stop"]:
        errors.append(f"run {run_id} has non-success planning outcome")
    if oom:
        errors.append(f"run {run_id} OOM detected")
    if backlog:
        errors.append(f"run {run_id} backlog detected")
    planning_duration = (
        latency_stats(event_values("planning_duration_ms")) if events else {}
    )
    if planning_duration and planning_duration["p95"] > MAX_PLANNING_P95_MS:
        errors.append(
            f"run {run_id} planning duration p95 "
            f"{planning_duration['p95']:.9g} ms exceeds 200 ms"
        )
    if rows and (sum(values("input_rate_hz")) <= 0 or sum(values("output_rate_hz")) <= 0):
        errors.append(f"run {run_id} input/output rates must be positive")
    return {
        "valid": not errors,
        "run_id": run_id,
        "sample_count": len(rows),
        "resources": {
            name: metric_stats(values(name)) if rows else None
            for name in ("cpu_percent", "gpu_percent", "ram_used_mb", "temperature_c")
        },
        "rates": {
            name: metric_stats(values(name)) if rows else None
            for name in ("input_rate_hz", "output_rate_hz")
        },
        "post_plan_delivery_latency_ms": (
            latency_stats(values("post_plan_delivery_latency_ms")) if rows else None
        ),
        "planning_event_count": len(events),
        "planning_duration_ms": planning_duration or None,
        "planning_outcomes": outcome_counts,
        "deadline_misses": deadline_misses,
        "oom_detected": oom,
        "backlog_detected": backlog,
        "input_drop_observed": drop_observed,
        "backlog_observed": backlog_observed,
        "input_drop_count": input_drops,
        "process_exit_codes": exits,
        "process_statuses": statuses,
        "errors": errors,
        "_rows": rows,
        "_events": events,
        "_run_uuid": run_uuid,
        "_started_utc": started_utc,
        "_finished_utc": finished_utc,
        "_started_mono": started_mono,
        "_finished_mono": finished_mono,
        "_playback": playback,
        "_observation_digest": observed_digest,
    }


def summarize(root):
    root = root.resolve(strict=True)
    errors = []
    input_sha, manifest, window, rates, provenance_sha = validate_input_manifest(
        root, errors
    )
    run_dirs = sorted(
        (path for path in root.iterdir() if path.name.startswith("run-")),
        key=lambda path: path.name,
    )
    if len(run_dirs) != 3:
        errors.append("benchmark must contain exactly three run directories")
    runs = []
    for run_dir in run_dirs:
        try:
            runs.append(summarize_run(
                run_dir, input_sha, window, rates, provenance_sha,
                manifest.get("provenance", {}).get("command", []),
                manifest.get("bag_sha256"),
                manifest.get("provenance", {}).get("ros_domain_id"),
            ))
        except ValueError as error:
            errors.append(str(error))
    run_ids = [run["run_id"] for run in runs]
    if sorted(run_ids) != REQUIRED_RUN_IDS or len(set(run_ids)) != 3:
        errors.append("run IDs must be exactly unique [1,2,3]")
    for run in runs:
        errors.extend(run["errors"])
    identities = [
        (
            run["_run_uuid"], run["_started_utc"], run["_finished_utc"],
            run["_started_mono"], run["_finished_mono"], run["_playback"],
            run["_observation_digest"],
        )
        for run in runs
    ]
    uuids = [value[0] for value in identities if value[0] is not None]
    pids = [value[5]["pid"] for value in identities if isinstance(value[5], dict)]
    digests = [value[6] for value in identities if value[6] is not None]
    if len(uuids) == len(runs) and len(set(uuids)) != len(runs):
        errors.append("run instance UUIDs must be unique")
    if len(pids) == len(runs) and len(set(pids)) != len(runs):
        errors.append("playback process identities must be unique")
    if len(digests) == len(runs) and len(set(digests)) != len(runs):
        errors.append("normalized observation digests reveal copied runs")
    comparable = [value for value in identities if value[1] is not None]
    comparable.sort(key=lambda value: value[1])
    for left, right in zip(comparable, comparable[1:]):
        if right[1] < left[2] or right[3] < left[4]:
            errors.append("run time evidence overlaps or monotonic order regresses")
            break
    all_rows = [row for run in runs for row in run.pop("_rows")]
    all_events = [event for run in runs for event in run.pop("_events")]
    for run in runs:
        for key in (
            "_run_uuid", "_started_utc", "_finished_utc", "_started_mono",
            "_finished_mono", "_playback", "_observation_digest",
        ):
            run.pop(key)
    duration_values = [event["planning_duration_ms"] for event in all_events]
    aggregate_duration = latency_stats(duration_values) if duration_values else None
    p95_gate = (
        aggregate_duration is not None
        and aggregate_duration["p95"] <= MAX_PLANNING_P95_MS
        and all(
            run["planning_duration_ms"] is not None
            and run["planning_event_count"] >= MIN_SAMPLES_PER_RUN
            and run["planning_duration_ms"]["p95"] <= MAX_PLANNING_P95_MS
            for run in runs
        )
    )
    gates = {
        "validated_bag": manifest.get("bag_sha256") is not None
        and not any("validated bag" in error for error in errors),
        "three_unique_runs": sorted(run_ids) == REQUIRED_RUN_IDS and len(set(run_ids)) == 3,
        "minimum_samples": all(run["sample_count"] >= MIN_SAMPLES_PER_RUN for run in runs),
        "process_exit": all(
            run["process_exit_codes"]
            and all(code == 0 for code in run["process_exit_codes"].values())
            and run["process_statuses"]
            and all(
                status["normalized"] == 0
                for status in run["process_statuses"].values()
                if isinstance(status, dict) and "normalized" in status
            )
            for run in runs
        ),
        "oom": not any(run["oom_detected"] for run in runs),
        "backlog": not any(run["backlog_detected"] for run in runs),
        "input_drop_observed": all(run["input_drop_observed"] for run in runs),
        "no_input_drops": sum(run["input_drop_count"] for run in runs) == 0,
        "backlog_observed": all(run["backlog_observed"] for run in runs),
        "deadline_misses": sum(run["deadline_misses"] for run in runs) == 0,
        "planning_outcomes": all(
            run["planning_event_count"] >= MIN_SAMPLES_PER_RUN
            and run["planning_outcomes"].get("failure", 0) == 0
            and run["planning_outcomes"].get("emergency_stop", 0) == 0
            for run in runs
        ),
        "planning_duration_p95_ms": p95_gate,
    }
    aggregate = {
        "sample_count": len(all_rows),
        "planning_event_count": len(all_events),
        "planning_duration_ms": aggregate_duration,
        "post_plan_delivery_latency_ms": (
            latency_stats([row["post_plan_delivery_latency_ms"] for row in all_rows])
            if all_rows else None
        ),
        "deadline_misses": sum(run["deadline_misses"] for run in runs),
        "planning_outcomes": {
            outcome: sum(run["planning_outcomes"].get(outcome, 0) for run in runs)
            for outcome in sorted(PLANNING_OUTCOMES)
        },
    }
    for name in (
        "cpu_percent", "gpu_percent", "ram_used_mb", "temperature_c",
        "input_rate_hz", "output_rate_hz",
    ):
        values = [row[name] for row in all_rows]
        aggregate[name] = metric_stats(values) if values else None
    valid = not errors and all(gates.values())
    return {
        "valid": valid,
        "input_manifest_sha256": input_sha,
        "bag_sha256": manifest.get("bag_sha256"),
        "runs": runs,
        "aggregate": aggregate,
        "gates": gates,
        "errors": errors,
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("benchmark_dir", type=Path)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    try:
        summary = summarize(args.benchmark_dir)
    except (KeyError, OSError, TypeError, ValueError, json.JSONDecodeError) as error:
        summary = {"valid": False, "errors": [str(error)]}
    print(json.dumps(summary, sort_keys=True, separators=(",", ":"), allow_nan=False))
    return 0 if summary["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

import csv
import hashlib
import importlib.util
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
SUMMARIZER = ROOT / "scripts/3d_nav/summarize_shadow_benchmark.py"
RUNNER = ROOT / "scripts/3d_nav/run_shadow_benchmark.sh"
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


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, value):
    path.write_text(json.dumps(value, sort_keys=True) + "\n", encoding="utf-8")


def make_benchmark(tmp_path, samples=30):
    validation = {
        "valid": True,
        "bag_sha256": "a" * 64,
        "duration_s": 60.0,
        "provenance": {"metadata_verified": True, "bag_path": "C:/staging/fixed-bag"},
    }
    validation_path = tmp_path / "bag_validation.json"
    write_json(validation_path, validation)
    input_manifest = {
        "schema_version": 2,
        "bag_sha256": validation["bag_sha256"],
        "bag_path": "C:/staging/fixed-bag",
        "bag_contract_sha256": "b" * 64,
        "bag_validator_sha256": "c" * 64,
        "bag_validation": {
            "file": validation_path.name,
            "sha256": digest(validation_path),
        },
        "required_run_ids": [1, 2, 3],
        "min_samples_per_run": 30,
        "max_planning_p95_ms": 200.0,
        "planning_duration_source": "structured-scan-event",
        "planning_event_schema": EVENT_COLUMNS,
        "post_plan_delivery_metric_is_gate": False,
        "window": {
            "clock": "runner_monotonic",
            "warmup_s": 5.0,
            "steady_s": 30.0,
            "cooldown_s": 5.0,
            "steady_start_s": 5.0,
            "steady_end_s": 35.0,
            "total_duration_s": 40.0,
            "coverage_tolerance_s": 0.5,
            "join_max_skew_s": 0.1,
        },
        "rates": {
            "bag_play_rate": 1.0,
            "input_min_hz": 5.0,
            "input_max_gap_s": 0.5,
            "output_min_hz": 0.1,
        },
        "provenance": {
            "runner_sha256": "1" * 64,
            "summarizer_sha256": "2" * 64,
            "launch_source_sha256": "3" * 64,
            "launch_install_sha256": "3" * 64,
            "planner_config_sha256": "5" * 64,
            "planner_config_install_sha256": "5" * 64,
            "scan_source_commit": "103bce48bd9de783511d20e286c5e6299b79e47a",
            "scan_install_tree_sha256": "7" * 64,
            "workspace_commit": "8" * 40,
            "workspace_dirty": False,
            "workspace_mode": "archive",
            "source_archive_sha256": "a" * 64,
            "source_sidecar_sha256": "d" * 64,
            "versions_lock_sha256": "e" * 64,
            "build_manifest_sha256": "f" * 64,
            "bag_validator_sha256": "b" * 64,
            "publisher_sha256": "c" * 64,
            "bag_contract_sha256": "d" * 64,
            "scan_install_prefix": "C:/staging/artifacts/3d_nav_feasibility/build/run/install",
            "ros_domain_id": 42,
            "rmw_implementation": "rmw_fastrtps_cpp",
            "command": [
                "run_shadow_benchmark.sh", "--bag", "C:/staging/fixed-bag",
                "--run-id", "<1|2|3>", "--benchmark-dir", "C:/staging/benchmark",
                "--duration-s", "30.0",
                "--scan-install-prefix", "C:/staging/artifacts/3d_nav_feasibility/build/run/install",
                "--build-manifest", "C:/staging/artifacts/3d_nav_feasibility/build/run/build_manifest.json",
                "--source-provenance", "C:/staging/source-provenance.json",
            ],
        },
        "mode": "planner-only-shadow",
        "pct_in_steady_state": False,
    }
    input_path = tmp_path / "input_manifest.json"
    write_json(input_path, input_manifest)
    input_sha = digest(input_path)
    provenance_sha = hashlib.sha256(json.dumps(
        input_manifest["provenance"], sort_keys=True, separators=(",", ":")
    ).encode()).hexdigest()
    for run_id in (1, 2, 3):
        run_dir = tmp_path / f"run-{run_id}"
        run_dir.mkdir()
        metrics = run_dir / "metrics.csv"
        with metrics.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
            writer.writeheader()
            for index in range(samples):
                elapsed = 5.02 + (29.96 * index / (samples - 1)) if samples > 1 else 5.02
                writer.writerow({
                    "run_id": run_id,
                    "sample_index": index,
                    "cycle_id": index,
                    "monotonic_elapsed_s": elapsed,
                    "resource_monotonic_elapsed_s": elapsed - 0.02,
                    "topic_monotonic_elapsed_s": elapsed + 0.02,
                    "event_monotonic_elapsed_s": elapsed,
                    "resource_topic_skew_s": 0.04,
                    "resource_event_skew_s": 0.02,
                    "cpu_percent": 20 + run_id + index / 10,
                    "gpu_percent": 30 + run_id,
                    "ram_used_mb": 2048 + index,
                    "temperature_c": 50 + run_id,
                    "input_rate_hz": 10.0,
                    "output_rate_hz": 5.0,
                    "post_plan_delivery_latency_ms": 5 + run_id + index / 10,
                    "input_max_gap_s": 0.1,
                    "input_drop_count": 0,
                    "input_drop_observed": 1,
                    "backlog_observed": 1,
                    "backlog_detected": 0,
                    "oom_detected": 0,
                })
        events = run_dir / "planning_events.csv"
        with events.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=EVENT_COLUMNS, lineterminator="\n")
            writer.writeheader()
            for cycle_id in range(samples):
                elapsed = 5.02 + (29.96 * cycle_id / (samples - 1)) if samples > 1 else 5.02
                writer.writerow({
                    "run_id": run_id,
                    "cycle_id": cycle_id,
                    "monotonic_elapsed_s": elapsed,
                    "window": "steady",
                    "producer": "scan_structured_planning_telemetry_v1",
                    "planning_duration_ms": 60 + run_id * 10 + cycle_id,
                    "deadline_miss": 0,
                    "outcome": "success",
                })
        bag_before = run_dir / "bag_snapshot_before.json"
        bag_after = run_dir / "bag_snapshot_after.json"
        snapshot = [{"path": "fixed.db3", "size": 123, "sha256": "a" * 64}]
        bag_before.write_text(json.dumps(snapshot, sort_keys=True) + "\n", encoding="utf-8")
        bag_after.write_text(json.dumps(snapshot, sort_keys=True) + "\n", encoding="utf-8")
        write_json(run_dir / "run_manifest.json", {
            "schema_version": 2,
            "run_id": run_id,
            "input_manifest_sha256": input_sha,
            "provenance_sha256": provenance_sha,
            "window": input_manifest["window"],
            "command": [
                "run_shadow_benchmark.sh", "--bag", "C:/staging/fixed-bag",
                "--run-id", str(run_id), "--benchmark-dir", "C:/staging/benchmark",
                "--duration-s", "30.0",
                "--scan-install-prefix", "C:/staging/artifacts/3d_nav_feasibility/build/run/install",
                "--build-manifest", "C:/staging/artifacts/3d_nav_feasibility/build/run/build_manifest.json",
                "--source-provenance", "C:/staging/source-provenance.json",
            ],
            "metrics": {"file": metrics.name, "sha256": digest(metrics)},
            "planning_events": {"file": events.name, "sha256": digest(events)},
            "bag_snapshot_before": {"file": bag_before.name, "sha256": digest(bag_before)},
            "bag_snapshot_after": {"file": bag_after.name, "sha256": digest(bag_after)},
            "process_exit_codes": {
                "scan_planner": 0,
                "bag_play": 0,
                "initial_path": 0,
                "metrics_collector": 0,
            },
            "process_statuses": {
                "scan_planner": {"raw": 0, "normalized": 0},
                "bag_play": {"raw": 124, "normalized": 0},
                "initial_path": {"raw": 0, "normalized": 0},
                "topic_collector": {"raw": 0, "normalized": 0},
                "tegrastats": {"raw": 0, "normalized": 0},
                "metrics_join": {"raw": 0, "normalized": 0},
                "planning_telemetry": {"raw": 0, "normalized": 0},
            },
        })
        manifest_path = run_dir / "run_manifest.json"
        run_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        normalized = {
            "metrics": [
                {key: value for key, value in row.items() if key != "run_id"}
                for row in csv.DictReader(metrics.open(newline="", encoding="utf-8"))
            ],
            "events": [
                {key: value for key, value in row.items() if key != "run_id"}
                for row in csv.DictReader(events.open(newline="", encoding="utf-8"))
            ],
        }
        run_manifest.update({
            "run_instance_uuid": f"00000000-0000-4000-8000-{run_id:012d}",
            "started_utc": f"2026-08-11T0{run_id}:00:00Z",
            "finished_utc": f"2026-08-11T0{run_id}:00:40Z",
            "started_monotonic_ns": run_id * 100_000_000_000,
            "finished_monotonic_ns": run_id * 100_000_000_000 + 40_000_000_000,
            "playback_identity": {
                "pid": 1000 + run_id,
                "bag_sha256": validation["bag_sha256"],
                "ros_domain_id": 42,
            },
            "observation_digest": hashlib.sha256(json.dumps(
                normalized, sort_keys=True, separators=(",", ":")
            ).encode()).hexdigest(),
        })
        write_json(manifest_path, run_manifest)
    return tmp_path


def run_summary(root):
    return subprocess.run(
        [sys.executable, str(SUMMARIZER), str(root)],
        text=True,
        capture_output=True,
        check=False,
    )


def load_summarizer():
    spec = importlib.util.spec_from_file_location("shadow_summary", SUMMARIZER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def rebind_metrics(run_dir):
    manifest_path = run_dir / "run_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["metrics"]["sha256"] = digest(run_dir / "metrics.csv")
    write_json(manifest_path, manifest)


def rebind_events(run_dir):
    manifest_path = run_dir / "run_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["planning_events"]["sha256"] = digest(run_dir / "planning_events.csv")
    write_json(manifest_path, manifest)


def rebind_input(root):
    input_path = root / "input_manifest.json"
    input_sha = digest(input_path)
    manifest = json.loads(input_path.read_text(encoding="utf-8"))
    provenance_sha = hashlib.sha256(json.dumps(
        manifest["provenance"], sort_keys=True, separators=(",", ":")
    ).encode()).hexdigest()
    for run_id in (1, 2, 3):
        path = root / f"run-{run_id}/run_manifest.json"
        run = json.loads(path.read_text(encoding="utf-8"))
        run["input_manifest_sha256"] = input_sha
        run["provenance_sha256"] = provenance_sha
        write_json(path, run)


def test_valid_three_run_summary_is_one_line_and_computes_all_metrics(tmp_path):
    completed = run_summary(make_benchmark(tmp_path))
    assert completed.returncode == 0, completed.stdout + completed.stderr
    assert completed.stderr == "" and completed.stdout.count("\n") == 1
    summary = json.loads(completed.stdout)
    assert summary["valid"] is True
    assert [run["run_id"] for run in summary["runs"]] == [1, 2, 3]
    assert all(run["sample_count"] == 30 for run in summary["runs"])
    first = summary["runs"][0]
    assert set(first["resources"]) == {
        "cpu_percent", "gpu_percent", "ram_used_mb", "temperature_c"
    }
    assert set(first["rates"]) == {"input_rate_hz", "output_rate_hz"}
    assert set(first["planning_duration_ms"]) == {"p50", "p95", "p99", "max"}
    assert first["planning_duration_ms"]["p95"] < 200.0
    assert set(first["post_plan_delivery_latency_ms"]) == {"p50", "p95", "p99", "max"}
    assert first["deadline_misses"] == 0
    assert first["process_exit_codes"]["scan_planner"] == 0
    assert summary["aggregate"]["sample_count"] == 90
    assert summary["aggregate"]["input_rate_hz"]["mean"] == pytest.approx(10.0)
    assert summary["aggregate"]["output_rate_hz"]["mean"] == pytest.approx(5.0)
    assert summary["gates"]["planning_duration_p95_ms"] is True


def test_percentiles_use_linear_interpolation():
    module = load_summarizer()
    values = list(range(1, 101))
    assert module.percentile(values, 0.50) == pytest.approx(50.5)
    assert module.percentile(values, 0.95) == pytest.approx(95.05)
    assert module.percentile(values, 0.99) == pytest.approx(99.01)


@pytest.mark.parametrize("damage", ["missing", "extra", "duplicate"])
def test_csv_schema_is_exact(tmp_path, damage):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/metrics.csv"
    rows = list(csv.reader(metrics.open(newline="", encoding="utf-8")))
    if damage == "missing":
        index = rows[0].index("gpu_percent")
        rows = [row[:index] + row[index + 1:] for row in rows]
    elif damage == "extra":
        rows[0].append("unbound_metric")
        for row in rows[1:]:
            row.append("1")
    else:
        rows[0][-1] = rows[0][0]
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        csv.writer(stream, lineterminator="\n").writerows(rows)
    rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "CSV schema" in " ".join(json.loads(completed.stdout)["errors"])


def test_short_sampling_fails_instead_of_defaulting_to_zero(tmp_path):
    completed = run_summary(make_benchmark(tmp_path, samples=29))
    assert completed.returncode != 0
    assert "sample" in " ".join(json.loads(completed.stdout)["errors"])


def test_steady_window_is_duration_not_row_count(tmp_path):
    root = make_benchmark(tmp_path)
    path = root / "input_manifest.json"
    manifest = json.loads(path.read_text(encoding="utf-8"))
    manifest["window"].update({
        "steady_s": 0.029, "steady_end_s": 5.029, "total_duration_s": 10.029
    })
    write_json(path, manifest)
    rebind_input(root)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "steady" in " ".join(json.loads(completed.stdout)["errors"]).lower()


@pytest.mark.parametrize("damage", ["outside", "duplicate", "skew", "coverage"])
def test_monotonic_window_join_is_fail_closed(tmp_path, damage):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/metrics.csv"
    rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
    if damage == "outside":
        rows[0]["monotonic_elapsed_s"] = "4.9"
    elif damage == "duplicate":
        rows[1]["monotonic_elapsed_s"] = rows[0]["monotonic_elapsed_s"]
    elif damage == "skew":
        rows[0]["topic_monotonic_elapsed_s"] = "5.5"
        rows[0]["resource_topic_skew_s"] = "0.52"
    else:
        for row, elapsed in ((rows[0], 5.6), (rows[-1], 34.4)):
            row["monotonic_elapsed_s"] = str(elapsed)
            row["resource_monotonic_elapsed_s"] = str(elapsed - 0.02)
            row["topic_monotonic_elapsed_s"] = str(elapsed + 0.02)
            row["event_monotonic_elapsed_s"] = str(elapsed)
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert damage in " ".join(json.loads(completed.stdout)["errors"]).lower() or damage == "outside"


def test_low_input_rate_or_large_gap_never_passes(tmp_path):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/metrics.csv"
    rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
    for row in rows:
        row["input_rate_hz"] = "0.001"
        row["input_max_gap_s"] = "2.0"
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "input" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_unobserved_input_drop_or_backlog_is_unknown_and_fails(tmp_path):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/metrics.csv"
    rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
    for row in rows:
        row["input_drop_observed"] = "0"
        row["backlog_observed"] = "0"
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "unknown" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_bag_rate_contract_cannot_be_weakened_in_manifest(tmp_path):
    root = make_benchmark(tmp_path)
    path = root / "input_manifest.json"
    manifest = json.loads(path.read_text(encoding="utf-8"))
    manifest["rates"]["input_min_hz"] = 0.001
    manifest["rates"]["input_max_gap_s"] = 999.0
    write_json(path, manifest)
    rebind_input(root)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "rebound" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_csv_extra_tail_cell_is_rejected(tmp_path):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/metrics.csv"
    rows = list(csv.reader(metrics.open(newline="", encoding="utf-8")))
    rows[1].append("undeclared")
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        csv.writer(stream, lineterminator="\n").writerows(rows)
    rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "cell" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_event_extra_tail_cell_is_rejected(tmp_path):
    root = make_benchmark(tmp_path)
    events = root / "run-1/planning_events.csv"
    rows = list(csv.reader(events.open(newline="", encoding="utf-8")))
    rows[1].append("undeclared")
    with events.open("w", newline="", encoding="utf-8") as stream:
        csv.writer(stream, lineterminator="\n").writerows(rows)
    rebind_events(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "cell" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_resource_topic_event_join_requires_same_unique_cycles(tmp_path):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/metrics.csv"
    rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
    rows[1]["cycle_id"] = rows[0]["cycle_id"]
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "one-to-one" in " ".join(json.loads(completed.stdout)["errors"])


@pytest.mark.parametrize("damage", ["missing_hash", "dirty", "command", "domain"])
def test_complete_runtime_provenance_is_mandatory(tmp_path, damage):
    root = make_benchmark(tmp_path)
    path = root / "input_manifest.json"
    manifest = json.loads(path.read_text(encoding="utf-8"))
    if damage == "missing_hash":
        del manifest["provenance"]["launch_install_sha256"]
    elif damage == "dirty":
        manifest["provenance"]["workspace_dirty"] = True
    elif damage == "command":
        manifest["provenance"]["command"][-1] = "0.029"
    else:
        manifest["provenance"]["ros_domain_id"] = 0
    write_json(path, manifest)
    rebind_input(root)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "provenance" in " ".join(json.loads(completed.stdout)["errors"]).lower() \
        or damage == "command"


@pytest.mark.parametrize("value", ["nan", "inf", "-inf", "not-a-number"])
def test_nonfinite_or_nonnumeric_samples_fail_closed(tmp_path, value):
    root = make_benchmark(tmp_path)
    metrics = root / "run-2/metrics.csv"
    rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
    rows[0]["post_plan_delivery_latency_ms"] = value
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_metrics(root / "run-2")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "finite" in " ".join(json.loads(completed.stdout)["errors"])


def test_duplicate_run_id_is_rejected(tmp_path):
    root = make_benchmark(tmp_path)
    manifest = json.loads((root / "run-3/run_manifest.json").read_text(encoding="utf-8"))
    manifest["run_id"] = 2
    write_json(root / "run-3/run_manifest.json", manifest)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "run IDs" in " ".join(json.loads(completed.stdout)["errors"])


def test_run_id_cannot_be_swapped_between_directories(tmp_path):
    root = make_benchmark(tmp_path)
    for directory, run_id in (("run-1", 2), ("run-2", 1)):
        path = root / directory / "run_manifest.json"
        manifest = json.loads(path.read_text(encoding="utf-8"))
        manifest["run_id"] = run_id
        write_json(path, manifest)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "directory" in " ".join(json.loads(completed.stdout)["errors"])


@pytest.mark.parametrize("artifact", ["input", "validation", "metrics", "events"])
def test_every_input_and_csv_hash_is_bound(tmp_path, artifact):
    root = make_benchmark(tmp_path)
    path = {
        "input": root / "input_manifest.json",
        "validation": root / "bag_validation.json",
        "metrics": root / "run-1/metrics.csv",
        "events": root / "run-1/planning_events.csv",
    }[artifact]
    with path.open("a", encoding="utf-8") as stream:
        stream.write("tampered")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "SHA-256" in " ".join(json.loads(completed.stdout)["errors"])


@pytest.mark.parametrize("signal", ["exit", "oom", "backlog", "deadline", "p95"])
def test_runtime_health_and_latency_gates_fail_closed(tmp_path, signal):
    root = make_benchmark(tmp_path)
    if signal == "exit":
        path = root / "run-1/run_manifest.json"
        manifest = json.loads(path.read_text(encoding="utf-8"))
        manifest["process_exit_codes"]["scan_planner"] = 1
        write_json(path, manifest)
    else:
        if signal in ("deadline", "p95"):
            events = root / "run-1/planning_events.csv"
            rows = list(csv.DictReader(events.open(newline="", encoding="utf-8")))
            for row in rows:
                row["planning_duration_ms"] = "250" if signal == "p95" else row["planning_duration_ms"]
                row["deadline_miss"] = "1"
            with events.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=EVENT_COLUMNS, lineterminator="\n")
                writer.writeheader()
                writer.writerows(rows)
            rebind_events(root / "run-1")
        else:
            metrics = root / "run-1/metrics.csv"
            rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
            for row in rows:
                row[f"{signal}_detected"] = "1"
            with metrics.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=COLUMNS, lineterminator="\n")
                writer.writeheader()
                writer.writerows(rows)
            rebind_metrics(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    errors = " ".join(json.loads(completed.stdout)["errors"]).lower()
    assert signal in errors or (signal == "exit" and "process" in errors)


def test_deadline_flag_cannot_disagree_with_latency(tmp_path):
    root = make_benchmark(tmp_path)
    metrics = root / "run-1/planning_events.csv"
    rows = list(csv.DictReader(metrics.open(newline="", encoding="utf-8")))
    rows[0]["planning_duration_ms"] = "250"
    rows[0]["deadline_miss"] = "0"
    with metrics.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=EVENT_COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_events(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "deadline" in " ".join(json.loads(completed.stdout)["errors"]).lower()


@pytest.mark.parametrize("value", ["nan", "inf", "-inf", "not-a-number"])
def test_planning_duration_event_must_be_finite(tmp_path, value):
    root = make_benchmark(tmp_path)
    events = root / "run-1/planning_events.csv"
    rows = list(csv.DictReader(events.open(newline="", encoding="utf-8")))
    rows[0]["planning_duration_ms"] = value
    with events.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=EVENT_COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_events(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "finite" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_planning_cycle_ids_must_be_unique_and_sequential(tmp_path):
    root = make_benchmark(tmp_path)
    events = root / "run-1/planning_events.csv"
    rows = list(csv.DictReader(events.open(newline="", encoding="utf-8")))
    rows[1]["cycle_id"] = rows[0]["cycle_id"]
    with events.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=EVENT_COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_events(root / "run-1")
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "cycle IDs" in " ".join(json.loads(completed.stdout)["errors"])


def test_failed_or_emergency_planning_cycle_fails_outcome_gate(tmp_path):
    root = make_benchmark(tmp_path)
    events = root / "run-1/planning_events.csv"
    rows = list(csv.DictReader(events.open(newline="", encoding="utf-8")))
    rows[0]["outcome"] = "emergency_stop"
    with events.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=EVENT_COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    rebind_events(root / "run-1")
    completed = run_summary(root)
    summary = json.loads(completed.stdout)
    assert completed.returncode != 0
    assert summary["gates"]["planning_outcomes"] is False
    assert "outcome" in " ".join(summary["errors"]).lower()


def test_missing_structured_planning_events_forces_p95_gate_false(tmp_path):
    root = make_benchmark(tmp_path)
    manifest_path = root / "run-1/run_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    del manifest["planning_events"]
    write_json(manifest_path, manifest)
    completed = run_summary(root)
    summary = json.loads(completed.stdout)
    assert completed.returncode != 0
    assert summary["gates"]["planning_duration_p95_ms"] is False
    assert "planning events" in " ".join(summary["errors"]).lower()


def test_run_window_and_provenance_must_match_fixed_input(tmp_path):
    root = make_benchmark(tmp_path)
    path = root / "run-2/run_manifest.json"
    manifest = json.loads(path.read_text(encoding="utf-8"))
    manifest["window"]["steady_end_s"] = 34.0
    manifest["provenance_sha256"] = "f" * 64
    write_json(path, manifest)
    completed = run_summary(root)
    assert completed.returncode != 0
    errors = " ".join(json.loads(completed.stdout)["errors"]).lower()
    assert "window" in errors and "provenance" in errors


def test_three_runs_require_unique_nonoverlapping_instances_and_observations(tmp_path):
    root = make_benchmark(tmp_path)
    for filename, columns in (("metrics.csv", COLUMNS), ("planning_events.csv", EVENT_COLUMNS)):
        source = root / f"run-2/{filename}"
        target = root / f"run-3/{filename}"
        rows = list(csv.DictReader(source.open(newline="", encoding="utf-8")))
        for row in rows:
            row["run_id"] = "3"
        with target.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=columns, lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    rebind_metrics(root / "run-3")
    rebind_events(root / "run-3")
    run2 = json.loads((root / "run-2/run_manifest.json").read_text(encoding="utf-8"))
    path = root / "run-3/run_manifest.json"
    run3 = json.loads(path.read_text(encoding="utf-8"))
    run3["run_instance_uuid"] = run2["run_instance_uuid"]
    run3["started_utc"] = run2["started_utc"]
    run3["finished_utc"] = run2["finished_utc"]
    run3["started_monotonic_ns"] = run2["started_monotonic_ns"]
    run3["finished_monotonic_ns"] = run2["finished_monotonic_ns"]
    run3["playback_identity"]["pid"] = run2["playback_identity"]["pid"]
    run3["observation_digest"] = run2["observation_digest"]
    write_json(path, run3)
    completed = run_summary(root)
    errors = " ".join(json.loads(completed.stdout)["errors"]).lower()
    assert completed.returncode != 0
    assert "uuid" in errors and "overlap" in errors and "copied" in errors


def test_process_raw_normalized_mapping_is_fixed(tmp_path):
    root = make_benchmark(tmp_path)
    path = root / "run-1/run_manifest.json"
    run = json.loads(path.read_text(encoding="utf-8"))
    run["process_statuses"]["tegrastats"] = {"raw": 130, "normalized": 0}
    write_json(path, run)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "mapping" in " ".join(json.loads(completed.stdout)["errors"]).lower()


def test_bag_pre_post_file_hashes_are_immutable(tmp_path):
    root = make_benchmark(tmp_path)
    after = root / "run-1/bag_snapshot_after.json"
    value = json.loads(after.read_text(encoding="utf-8"))
    value[0]["sha256"] = "b" * 64
    write_json(after, value)
    path = root / "run-1/run_manifest.json"
    run = json.loads(path.read_text(encoding="utf-8"))
    run["bag_snapshot_after"]["sha256"] = digest(after)
    write_json(path, run)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "bag files changed" in " ".join(json.loads(completed.stdout)["errors"])


def test_invalid_bag_validation_never_enters_benchmark_summary(tmp_path):
    root = make_benchmark(tmp_path)
    validation = root / "bag_validation.json"
    value = json.loads(validation.read_text(encoding="utf-8"))
    value["valid"] = False
    write_json(validation, value)
    manifest_path = root / "input_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["bag_validation"]["sha256"] = digest(validation)
    write_json(manifest_path, manifest)
    input_sha = digest(manifest_path)
    for run_id in (1, 2, 3):
        path = root / f"run-{run_id}/run_manifest.json"
        run = json.loads(path.read_text(encoding="utf-8"))
        run["input_manifest_sha256"] = input_sha
        write_json(path, run)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "validated bag" in " ".join(json.loads(completed.stdout)["errors"])


def test_bag_validation_requires_verified_metadata(tmp_path):
    root = make_benchmark(tmp_path)
    validation = root / "bag_validation.json"
    value = json.loads(validation.read_text(encoding="utf-8"))
    value["provenance"]["metadata_verified"] = False
    write_json(validation, value)
    manifest_path = root / "input_manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["bag_validation"]["sha256"] = digest(validation)
    write_json(manifest_path, manifest)
    input_sha = digest(manifest_path)
    for run_id in (1, 2, 3):
        path = root / f"run-{run_id}/run_manifest.json"
        run = json.loads(path.read_text(encoding="utf-8"))
        run["input_manifest_sha256"] = input_sha
        write_json(path, run)
    completed = run_summary(root)
    assert completed.returncode != 0
    assert "metadata" in " ".join(json.loads(completed.stdout)["errors"])


def test_runner_contract_is_validated_planner_only_and_motion_disconnected():
    text = RUNNER.read_text(encoding="utf-8")
    assert "validate_feasibility_bag.py" in text
    assert "bag_validation.json" in text and "input_manifest.json" in text
    assert "sha256sum" in text
    assert "required_run_ids" in text and "1,2,3" in text
    assert "metrics.csv" in text and "run_manifest.json" in text
    assert "planning_events.csv" in text
    assert "ros2 bag play" in text and "--clock" in text
    assert "go2_3d_nav_bringup scan_shadow.launch.py" in text
    assert "shadow_mode:=true" in text and "use_sim_time:=true" in text
    assert "publish_test_initial_path.py" in text
    assert "tegrastats" in text
    assert 'OUTPUT_TOPIC="/go2_3d_shadow/planning/bspline"' in text
    assert "from scan_planner_msgs.msg import Bspline" in text
    assert "ros2 topic delay" not in text
    assert "post_plan_delivery_latency_ms" in text
    assert "planning_duration_ms" in text
    assert "monotonic" in text
    assert "warmup" in text and "steady" in text and "cooldown" in text
    assert "ROS_LOCALHOST_ONLY=1" in text
    assert "ROS_DOMAIN_ID" in text
    assert "export PYTHONDONTWRITEBYTECODE=1" in text
    assert text.index("export PYTHONDONTWRITEBYTECODE=1") < text.index("python3")
    assert ".benchmark.private-lock" in text and "lock_owned" in text
    assert "mv -T -n" in text and "temporary_inode" in text
    assert "failure_manifest.json" in text
    assert "ros2 node list" in text and "ros2 topic info" in text
    assert "def aligned" not in text
    assert text.index("SOURCE_SIDECAR") < text.index('mkdir -p -- "$benchmark_dir"')
    assert text.index('mkdir -- "$lock_dir"') < text.index('mktemp -d "$benchmark_dir/')
    assert text.index('mkdir -- "$lock_dir"') < text.index("ros2 launch")
    assert text.index("ros2 launch") < text.rindex("mv -T")
    assert text.rindex("mv -T") < text.rindex('rmdir -- "$lock_dir"')
    assert "preflight_json" in text
    assert "--scan-install-prefix" in text
    assert "--build-manifest" in text
    assert "--source-provenance" in text
    assert "feasibility_provenance.py" in text and " preflight " in text
    assert 'source "$SCAN_INSTALL_PREFIX/setup.bash"' in text
    assert 'source "$WORKSPACE_ROOT/install/setup.bash"' not in text
    assert "bag_validator_sha256" in text and "publisher_sha256" in text
    assert "mv -T -n" in text and "stat -c '%d:%i'" in text
    assert "failure target occupied; evidence preserved at" in text
    assert "input_drop_observed" in text
    assert '"input_drop_count",\n        0.0' not in text
    assert "run_instance_uuid" in text and "observation_digest" in text
    assert "cleanup_for_signal" in text
    assert "/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-" in text
    assert "/artifacts/3d_nav_feasibility/benchmark" in text
    assert 'benchmark_dir" != "$WORKSPACE_ROOT/artifacts/3d_nav_feasibility/benchmark' in text
    lowered = text.lower()
    for forbidden in (
        "ros2 launch nav2", "ros2 run nav2", "ros2 launch unitree",
        "go2-motion-sender", "run_pct", "pct_offline", "pct_planner",
        "sudo ", "rm -rf",
    ):
        assert forbidden not in lowered


def test_shadow_launch_and_message_import_policy_writes_no_pyc(tmp_path):
    for relative in ("launch/__init__.py", "scan_planner_msgs/__init__.py", "scan_planner_msgs/msg.py"):
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("VALUE = 1\n", encoding="utf-8")
    environment = dict(os.environ)
    environment.update({
        "PYTHONDONTWRITEBYTECODE": "1",
        "PYTHONPATH": str(tmp_path),
    })
    completed = subprocess.run(
        [sys.executable, "-c", "import launch; import scan_planner_msgs.msg"],
        cwd=tmp_path, env=environment, capture_output=True, text=True, check=False,
    )
    assert completed.returncode == 0, completed.stderr
    assert not list(tmp_path.rglob("*.pyc"))
    assert not list(tmp_path.rglob("__pycache__"))

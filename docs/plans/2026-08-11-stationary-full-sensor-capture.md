# Stationary Full-Sensor Capture Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Build a reusable, fail-closed stationary Livox/FAST-LIO/D435 capture tool with structured safety gates, deterministic cleanup and auditable bag validation.

**Architecture:** A Bash state machine owns canonical inputs, private artifact lifecycle, ROS environments, process groups and phase evidence. Two ROS-optional Python CLIs provide testable rate/odometry metrics and graph/TF/bag/validator gates; their pure functions are fully exercised without Jetson hardware.

**Tech Stack:** Bash 4, Python 3.8 standard library, ROS 2 Foxy CLI/rclpy at runtime, pytest, rosbag2 SQLite.

---

### Task 1: Structured topic and stationary odometry probe

**Files:**
- Create: `scripts/3d_nav/topic_rate_probe.py`
- Create: `test/test_stationary_full_sensor_capture.py`

**Steps:**

1. Add failing tests for monotonic receive-rate summaries, frame/type rejection, endpoint metadata, and odometry maximum linear/angular speed, position drift and yaw drift using caller-supplied limits.
2. Run `python -m pytest test/test_stationary_full_sensor_capture.py -q` and verify failures are caused by the missing module/API.
3. Implement pure summary functions and a `python3 -u` rclpy CLI that emits one JSON object and returns nonzero on any threshold failure.
4. Re-run the targeted tests and keep only the minimum QoS/runtime code needed by the capture contract.

### Task 2: Graph, edge-owner, device, bag and validator gates

**Files:**
- Create: `scripts/3d_nav/capture_node_gate.py`
- Modify: `test/test_stationary_full_sensor_capture.py`

**Steps:**

1. Add failing tests for exactly one `/laser_mapping`, rejection of `/laserMapping` and duplicates, exact endpoint node/GID/QoS parsing, sampled TF edge plus unique endpoint ownership, complete D435 identity/profile/global-time checks, metadata path traversal, SQLite integrity, and validator classification.
2. Verify RED with the targeted pytest command.
3. Implement small pure parsers plus CLI subcommands. Accept validator exit 1 only when all non-static checks pass and the exact failed edge groups are `lidar_extrinsic` and `d435_extrinsic`.
4. Re-run targeted tests and Python compilation.

### Task 3: Empty-environment preflight and artifact state machine

**Files:**
- Create: `scripts/3d_nav/capture_stationary_full_sensors.sh`
- Modify: `test/test_stationary_full_sensor_capture.py`

**Steps:**

1. Add failing fixtures for required CLI inputs, canonical/no-symlink paths, caller-owned mode-0700 output parent, lock contention, new private run creation, raw JSONL phase evidence, and atomic no-replace success/failure promotion.
2. Add an `env -i` fixture proving `--preflight-init-only` assigns paths before sourcing the explicit Foxy, Livox, FAST, RealSense and Unitree local setup files and never invokes `ros2`, a driver or a recorder.
3. Verify RED.
4. Implement argument validation, controlled environment construction, locking, phase recording and finalization. Do not source aggregate FAST `setup.bash`.
5. Verify GREEN and `bash -n scripts/3d_nav/capture_stationary_full_sensors.sh`.

### Task 4: Runtime safety, launch and cleanup contract

**Files:**
- Modify: `scripts/3d_nav/capture_stationary_full_sensors.sh`
- Modify: `test/test_stationary_full_sensor_capture.py`

**Steps:**

1. Add failing fake-command fixtures for pre-launch control silence, capture-time abort on `/cmd_vel`, `/go2/manual_cmd_vel` or `/api/sport/request`, unchanged publisher endpoint sets, Livox/FAST/D435 start order, exact FAST false parameters, D435 identity/stream parameters, per-edge TF owner proof, explicit record topics and `/tf_static` QoS.
2. Add failing cleanup fixtures that require recorder PGID SIGINT and metadata flush before D435, FAST and Livox stop; prove TERM/KILL escalation and first-error retention.
3. Verify RED.
4. Implement the minimal process-group orchestration and evidence commands. The script must contain no command publisher, controller launch or static-transform publisher.
5. Verify GREEN.

### Task 5: Bag integrity, final manifest and operator notes

**Files:**
- Modify: `scripts/3d_nav/capture_stationary_full_sensors.sh`
- Modify: `compat/foxy/fast_lio/README.md`
- Modify: `test/test_stationary_full_sensor_capture.py`

**Steps:**

1. Add failing tests requiring camera color/depth info topics, safe metadata relative paths, SQLite integrity evidence, bag/validator hashes, `raw_success`/`fusion_complete` manifest fields and exact partial-fusion classification.
2. Verify RED.
3. Implement final integrity/validator gates and document the required CLI, preflight-only mode, no-motion boundary and explicit setup sequence.
4. Verify targeted tests, compilation and Bash syntax.

### Task 6: Repository verification and commit

**Files:** All files above only.

**Steps:**

1. Run `python -m pytest test/test_stationary_full_sensor_capture.py -q`.
2. Run `python -m pytest test -q` and `python -m pytest bringup/test -q`.
3. Run `python -m py_compile scripts/3d_nav/topic_rate_probe.py scripts/3d_nav/capture_node_gate.py` and `bash -n scripts/3d_nav/capture_stationary_full_sensors.sh` in a Bash environment.
4. Run `git diff --check` and inspect the complete diff for forbidden publishers, aggregate setup use and unrelated changes.
5. Commit the implementation with its tests and notes. Do not access or run Jetson nodes.

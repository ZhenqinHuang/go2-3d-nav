# Stationary Full-Sensor Capture Design

## Scope

Provide a reusable, fail-closed Jetson capture tool for a motionless Go2. It
starts only the pinned Livox MID360s driver, the capture-only FAST-LIO binary,
and the existing clean D435i driver, records an explicit sensor topic list,
then stops every process and validates the bag. It never starts a controller,
publishes velocity commands, publishes a static sensor extrinsic, or writes an
active map.

This is an isolated capture contract, not a general online TF coexistence
tool. Before any driver starts, both `/tf` and `/tf_static` must have zero
publishers. During capture, `/tf` must have exactly the FAST-LIO endpoint and
`/tf_static` exactly the D435 endpoint. Stock Foxy does not expose publisher
GIDs with received Python messages, so this restriction is required to prove
ownership without adding a compiled probe.

## Architecture

`capture_stationary_full_sensors.sh` owns argument validation, private output
creation, environment setup, phase transitions, process groups, safety gates,
recording, evidence and reverse-order cleanup. It invokes two small Python
helpers:

- `topic_rate_probe.py` subscribes with controlled QoS and emits structured
  count, duration, rate, type and frame JSON.
- `capture_node_gate.py` validates the exact ROS node and publisher/TF evidence,
  and audits raw rosbag metadata/SQLite timing plus offline frame coverage,
  without launching or publishing anything.

The shell process sources `/opt/ros/foxy/setup.bash`, the final Livox
`local_setup.bash`, and the final FAST-LIO `local_setup.bash` explicitly. It
never sources the aggregate FAST install `setup.bash`. RealSense and Unitree
message environments are explicit command-line inputs and are used only by the
processes or read-only gates that need them.

## Inputs and identity

Required absolute parameters identify the final Livox and FAST setup files,
FAST binary and parameter YAML, RealSense local setup and librealsense library
directory, the clean RealSense source root, Unitree local setup, D435 SDK camera
serial, validator, bag contract,
output root and capture duration. The caller also supplies the expected D435
VID/PID, ASIC serial, firmware, USB path, depth/color profiles and global-time
setting. This capture contract fixes both image profiles to `424,240,15`,
which the observed D435i reports for Depth Z16 and Color RGB8; the launch passes
both values explicitly and the runtime identity gate rejects fallback profiles.
The manifest records requested and observed profiles separately. Stationary
limits for linear speed, angular speed, position drift and yaw drift are
mandatory inputs; the tool does not invent safety thresholds.
The FAST odometry/point-cloud publisher reliability is also a mandatory
`reliable` or `best_effort` input. Endpoint gates, subscribers and the final
manifest all use that exact value so a fixed build cannot be silently checked
against a different QoS assumption.
Canonical files and directories must exist,
must not traverse symlink components, and are recorded with hashes or stable
identities before launch.
The RealSense source HEAD, exact tag, package version and observed runtime build
banner are recorded separately; the manifest never infers one version from
another.

`--preflight-init-only` validates and sources the same inputs under an empty,
controlled environment, creates only private evidence, and exits before any
ROS driver, node or recorder command. This mode protects the initialization
order that failed in the ad-hoc prototype.

## State and evidence

Every phase appends a raw JSON-line status containing timestamp, phase, state,
exit code and reason. A trap records the first failing phase, process IDs,
commands, source identities and graph evidence. A final manifest distinguishes:

- `raw_success=true, fusion_complete=true`: the bag contract passes.
- `raw_success=true, fusion_complete=false`: validator exit 1 is accepted only
  when every non-static-extrinsic input, timing, QoS and frame check passes and
  the exact missing TF edge groups are `lidar_extrinsic` and
  `d435_extrinsic`.
- `raw_success=false`: any other gate or validator result.

The output parent is identity-checked and locked. Work occurs in a new private
temporary directory, and the whole result is atomically promoted without
replacement to a success or failure name. Success and failure directories
remain private and auditable; no result is silently overwritten.

## Runtime safety gates

Before launch, `/cmd_vel`, `/go2/manual_cmd_vel` and `/api/sport/request` must
be silent for the configured observation window. Their publisher endpoint
sets are snapshotted. During capture, read-only watchdog subscribers abort on
the first message from any of the three topics. A separate safety supervisor
immediately terminates every registered capture process group if one of those
watchdogs exits, including during sensor bring-up. Watchdog readiness is
bounded and proves both subscription creation and process liveness. Publisher
sets must match the pre-launch snapshot after cleanup.

Livox must expose the expected raw LiDAR and IMU types, frames and rates. Every
required topic records its endpoint node, GID and QoS, not only its name/type.
Its startup rate gate records the two serialized topics with the C++ rosbag2
recorder after a bounded warm-up, flushes with SIGINT, verifies metadata and
SQLite integrity/counts, and calculates rate, duration, timestamp regressions
and maximum gaps from recorder timestamps. All recorded messages are then
deserialized offline to prove type and header-frame coverage. This keeps large
`CustomMsg` Python callback cost out of the real-time rate measurement without
lowering the caller-supplied minimum rates.
FAST-LIO must have exactly one `/laser_mapping` node, no `/laserMapping` alias,
and all five write-producing parameters must read false. Only FAST-LIO may own
`camera_init -> body`. The edge is sampled continuously and accepted only when
the isolated topic endpoint set proves `/laser_mapping` is its sole possible
owner. Node and topic-owner discovery share one bounded startup wait: an absent
target may remain pending, but a legacy/duplicate node, nonzero wrong owner,
type or QoS fails immediately, as does the launched process exiting. Ambient
zero-publisher checks, final graph comparisons and post-D435 owner rechecks do
not use this discovery allowance. D435 is
pinned to the complete supplied USB/SDK identity, enables the supplied depth
and color profiles plus aligned depth only, disables IMU and point cloud,
verifies global-time, and publishes only its internal static TF at rate zero.
On the Jetson aarch64 librealsense build the base post-processing block is named
`Align`, so the actual ROS parameter is `align.enable`, not the x86-specific
`align_depth.enable` alias. The private node YAML sets `align.enable=true`, and
the runtime gate must read that exact parameter back as true before accepting
aligned depth.
Its internal edges likewise require matching endpoint/GID evidence. No
body/base-to-camera or body/base-to-Livox static transform is created by this
tool.

Each D435 image rate probe has a bounded discovery/readiness phase. Only the
first message with the configured ROS type and exact expected frame ends that
phase; that sample and every earlier wrong-frame sample are excluded. The probe
then opens a fresh, complete rate window with the original minimum rate and
continuity limits. The three FAST odometry/cloud rate probes use the same
bounded readiness before their full observation windows; the Livox raw bag gate
does not.

The isolated `/tf` and `/tf_static` endpoint contracts are monitored by two
long-lived rclpy graph processes. They query the graph once per second and
atomically refresh owner/GID/QoS evidence; they do not repeatedly start ROS CLI
processes. Stale evidence or a monitor exit aborts capture.

The structured odometry gate records maximum linear/angular speed, position
drift and yaw drift over the observation window and compares them only with the
caller-supplied limits. Topic rate gates also require sample continuity: the
sample span and maximum inter-sample gap must exclude a short burst followed by
a long stall. Exceeding any limit aborts before recording.

The bag records an explicit topic list, including color/depth camera-info needed
for calibration, and supplies a transient-local/reliable QoS override for
`/tf_static`. The recorder has its own process group; SIGINT must flush it
before any sensor stops. Metadata relative files are resolved inside the bag,
and every SQLite fragment must pass `PRAGMA integrity_check`. Stop order is
always bag, D435, FAST-LIO, Livox. Every launched command is isolated in a
process group and escalates from SIGINT to SIGTERM to SIGKILL only when
necessary. The final full bag repeats the same raw Livox SQLite timing and
offline frame audit before the complete contract validator runs.

## Testing

Python tests exercise rate math, type/frame failures, exact node identity,
duplicate rejection, TF ownership and the narrow fusion-incomplete validator
classification. A shell fixture runs empty-environment preflight where a
production-like Linux Bash runtime is available, and a mock fixture exercises
process-group escalation. Pure tests cover phase evidence, watchdog ordering,
reverse cleanup and absence of command/static-TF publishers. Repository tests
and `bash -n`/Python compilation remain required.

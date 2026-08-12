# SCAN shadow bringup

This package starts only `scan_planner_node` in `/go2_3d_shadow` and refuses
`shadow_mode=false`. No controller or robot interface is launched. The planner
currently has no velocity endpoint; a defensive shadow remap is reserved in
case that changes upstream.

The data contract is entirely in `camera_init`: `/Odometry`,
`/cloud_registered`, and the test `initial_path` must use that frame. A path in
another global frame needs an explicit upstream conversion before entering this
bringup. The empty sliding-map frame disables SCAN's extra TF broadcast.

D435 fusion is not implemented. Add a validated pre-fusion adapter before
claiming depth or terrain input. Upstream RViz markers may retain hard-coded
frame assumptions, so they are non-safety diagnostics only. Representative
full-bag SCAN runtime validation is pending.

The one-shot test path publisher fails closed until it has observed replay
`/clock`, the exact configured TF edge, matching-frame `/Odometry`, fresh
nonzero message stamps, and at least one discovered `initial_path` subscriber.
Those conditions must remain continuously true for the configurable 0.5 s
readiness settle delay (`--readiness-settle-delay`); any loss resets that
pre-publish timer. After publishing it separately keeps the transient-local
publisher and subscriber alive for a fixed 0.5 s delivery grace. This
Foxy-portable grace is not an end-to-end planner acknowledgement; runtime
evidence still comes from representative bag replay.

## Shadow benchmark

`scripts/3d_nav/run_shadow_benchmark.sh` accepts only a bag that passes the
fixed feasibility contract and launches the planner-only shadow bringup with
looped `--clock` replay. Run IDs are exactly 1, 2, and 3, and every run binds
the same input manifest plus its metrics CSV by SHA-256. The steady-state run
does not invoke the offline global planner or any execution node.

One runner monotonic clock defines a 5 s warmup, at least 30 s of steady state,
and a 5 s cooldown. Resource, topic, and planning-event observations carry that
clock, must cover both ends of the steady window, and are joined one-to-one with
at most 100 ms skew. Row count alone is never accepted as elapsed duration.
Input rate and maximum gap remain bound to the validated bag contract at replay
rate 1.0; any input drop, backlog, low rate, missing match, or timestamp
regression fails the run.

The fixed input also binds the runner and summarizer, source and installed
launch/config files, SCAN source commit and installed tree, bag/validator/
contract, RMW implementation, isolated ROS domain, and the complete command
template. Archive deployments use `scripts/3d_nav/export_feasibility_source.sh`
to atomically create one private `<name>.bundle/` containing the source tar and
`source-provenance.json` from the clean main worktree and three clean pinned
vendor repositories. The bundle promotion is no-clobber, so an archive can
never be paired with a pre-existing sidecar. The sidecar binds every regular
file and symlink in the archive, the exact extracted-tree closure, dependency
commits, and workspace commit. Added or modified vendor/build input is therefore
rejected. It is also the common source identity consumed by the FAST-LIO
staging builder.

`scripts/3d_nav/build_foxy_feasibility.sh` requires that sidecar, holds a
private build lock, re-extracts the verified archive into a private tree, and
writes `build_manifest.json` beside the actual nested
`artifacts/3d_nav_feasibility/build/<id>/install` prefix after a successful
build. Colcon discovery is explicitly limited to that extracted tree with
`--base-paths`; it never discovers packages from the caller's working
directory. A pre-build snapshot binds the patched source closure, and manifest
creation plus every benchmark preflight recomputes it. The artifact parents,
per-build directory, and lock must remain same-inode, current-user, mode-0700
non-symlink directories; a missing, replaced, or nonempty lock blocks success.
The manifest binds its source sidecar, exact patched/build/install/Foxy roots,
command/environment files,
installed tree, launch/config pair, and pinned SCAN commit
`103bce48bd9de783511d20e286c5e6299b79e47a`, and exact source/install artifact
hashes. A `--symlink-install` tree is supported only when every resolved target
has a recorded patched-source, private-build/install, or `/opt/ros/foxy` role; dangling
or other external links fail. The runner disables Python bytecode writes for
all child processes and requires the complete install closure to remain
unchanged after each run. Missing or inconsistent evidence blocks before
benchmark output is created. A staging tree that still has `.git` must
additionally be clean and match the sidecar commit. The runner takes
`--scan-install-prefix`,
`--build-manifest`, and `--source-provenance` explicitly; it never assumes a
workspace-root `install/` exists.

```bash
bash scripts/3d_nav/export_feasibility_source.sh \
  --output-dir /home/nvidia/Go2_Nav_ws_staging \
  --name 3d-nav-feasibility-<commit>-<timestamp>
bundle=/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-<commit>-<timestamp>.bundle
tar -xf "$bundle/3d-nav-feasibility-<commit>-<timestamp>.tar" \
  -C /home/nvidia/Go2_Nav_ws_staging
cd /home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-<commit>-<timestamp>
build_root="$(bash scripts/3d_nav/build_foxy_feasibility.sh \
  --source-provenance "$bundle/source-provenance.json")"
bash scripts/3d_nav/run_shadow_benchmark.sh --bag <validated-bag> --run-id 1 \
  --scan-install-prefix "$build_root/install" \
  --build-manifest "$build_root/build_manifest.json" \
  --source-provenance "$bundle/source-provenance.json"
```

All three runs bind the identical manifest and complete pre/post bag-file hash
snapshots. Each run also records a UUID, UTC and monotonic start/finish,
playback identity, and normalized observation digest; copied, overlapping, or
duplicate runs are rejected. The runner selects an unused localhost-only ROS
domain, holds a private non-symlink directory lock before any per-run temporary
output through atomic no-replace promotion, and audits the graph before,
during, and after replay for ambient
execution nodes and control publishers. Failures are promoted with logs, a
phase-tagged failure manifest, and raw plus normalized subprocess statuses
instead of being silently discarded. Only SCAN raw status 0/130/143 and bag
play raw status 0/124 normalize to success; every other child requires raw 0.
Shared validation/input evidence is established under that lock with inode-
checked no-replace promotion. Interrupted-run failure targets use random names;
if a non-cooperating process occupies a target, the unique temporary evidence
is retained and its path is printed rather than deleted.

The collector records Jetson-wide CPU, GPU, RAM, and temperature samples plus
shadow input/output rates and maximum input gap. It does not claim zero drops
or zero backlog from rate samples. Until a bound collector proves both
observations, `input_drop_observed=false` and `backlog_observed=false`, their
gates remain false, and the runner exits nonzero. Replay `/clock` minus the `start_time` carried by
`/go2_3d_shadow/planning/bspline` is recorded only as
`post_plan_delivery_latency_ms`. Upstream assigns that timestamp after planning,
so this observation is not planning duration and never satisfies the planning
p95 gate.

The gate requires a separately bound `planning_events.csv` with structured
`run_id,cycle_id,monotonic_elapsed_s,window,producer,planning_duration_ms,`
`deadline_miss,outcome` events. Future
telemetry must emit one event for every success, failure, and emergency-stop
cycle; parsing SCAN stdout or its unassigned `DataDisp` fields is not accepted.
The pinned SCAN source does not publish those events yet, and this task
deliberately does not modify upstream SCAN. The runner therefore preserves an
empty contract artifact and exits nonzero; the summary remains fail-closed until
instrumentation is implemented, drop/backlog observation is trustworthy, and
at least 30 structured events exist for every run.
`summarize_shadow_benchmark.py` requires at
least 30 samples per run, rejects incomplete or non-finite evidence, and fails
when any run has OOM, backlog, deadline misses, abnormal process status, or a
structured planning-duration p95 above 200 ms.

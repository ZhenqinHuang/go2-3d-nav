# Go2 PCT + SCAN Production Web Console Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** Replace the active 2D Nav2 navigation path with an operator-confirmed PCT global planner and SCAN local planner/controller workflow while reusing the existing Web console and fail-closed Go2 motion chain.

**Architecture:** Keep the React/Three.js frontend, aiohttp server, authentication, control lease, emergency stop, read-only rosbridge, UDP sender, robot-side gateway and watchdogs. Extend the existing mapping/navigation managers with an immutable 3D map bundle, isolated PCT build/query subprocesses, a production SCAN launch in `navi_mode=3`, and explicit `NAV_READY`/goal-confirmation gates. Remove Nav2 and 2D-map runtime code only after the PCT/SCAN replacement and rollback evidence are complete.

**Tech Stack:** Ubuntu 20.04, ROS 2 Foxy, Python 3.8/aiohttp/pytest, React 19, TypeScript, Vite, Vitest, Three.js, rosbridge (read-only), PCT Planner/CUDA/CuPy/Open3D, SCAN-Planner/C++17, ROS 2 launch/ament/colcon, Bash/systemd, SHA-256 manifests.

---

## Execution rules

- Work only in `D:\Github\go2-3d-nav-publish\.worktrees\Web-console` on branch `Web-console`.
- Preserve `backup/web-console-base-20260812` and the verified offline bundle recorded in `docs/DEVELOPMENT_LOG.md`.
- Use TDD for every behavior change: add one focused failing test, observe the expected failure, implement the minimum, rerun the focused test, then run the affected suite.
- Do not edit or start Jetson services during Tasks 1–14. Task 15 is a separately gated staging/commissioning procedure requiring an operator at the robot.
- Never make the browser a ROS writer. `/ws/ros` remains read-only.
- Never let PCT or Web code send velocity, UDP, SportClient or `/lowcmd` commands.
- SCAN is the only new navigation `/cmd_vel` publisher, and only after Nav2 has been removed from the active runtime and ownership checks pass.
- Commit after every task using the listed commit message; do not combine unrelated cleanup.

### Task 1: Import and freeze the proven PCT/SCAN feasibility assets

**Files:**
- Create: `manifests/go2_3d_nav_versions.lock`
- Create: `manifests/go2_3d_nav_foxy.repos`
- Create: `compat/foxy/scan_planner/README.md`
- Create: `compat/foxy/scan_planner/0001-foxy-api.patch`
- Create: `compat/foxy/scan_planner/0002-foxy-plan-env-callbacks.patch`
- Create: `compat/foxy/scan_planner/0003-export-pcl-dependency.patch`
- Create: `scripts/3d_nav/feasibility_provenance.py`
- Create: `scripts/3d_nav/build_foxy_feasibility.sh`
- Create: `scripts/3d_nav/pct_offline_driver.py`
- Create: `scripts/3d_nav/run_pct_offline.sh`
- Create: `scripts/3d_nav/validate_pct_route.py`
- Create: `src/Go2_navigation/go2_3d_nav_bringup/launch/scan_shadow.launch.py`
- Create: `src/Go2_navigation/go2_3d_nav_bringup/config/scan_shadow.yaml`
- Create: `src/Go2_navigation/go2_3d_nav_bringup/test/test_scan_shadow_contract.py`
- Create: `test/test_pct_offline_contract.py`
- Create: `test/interface/test_3d_source_provenance.py`

**Step 1: Write the failing provenance contract**

```python
def test_pinned_sources_and_foxy_patches_are_present():
    lock = (ROOT / "manifests/go2_3d_nav_versions.lock").read_text()
    assert "35cd73fd82bcd51bc538429294af7646b2a09815" in lock
    assert "103bce48bd9de783511d20e286c5e6299b79e47a" in lock
    assert len(list((ROOT / "compat/foxy/scan_planner").glob("*.patch"))) == 3
```

Also assert that the build script writes only under an explicit staging/install root and does not launch ROS nodes, publish `/cmd_vel`, or alter systemd.

**Step 2: Verify RED**

Run: `python -m pytest -q test/interface/test_3d_source_provenance.py`
Expected: FAIL because the manifest and compatibility files are absent.

**Step 3: Import the exact committed assets**

Fetch `codex/3d-nav-foxy-feasibility` from `source-local`, then copy only the listed manifests, compatibility patches, PCT smoke wrapper/validator, SCAN shadow package and focused tests. Do not commit `src/vendor`; the reproducible build fetches the pinned source. Preserve the PCT wrapper as evidence and a regression oracle; Task 3 must share its proven native-closure and coordinate logic rather than silently replace it.

**Step 4: Verify GREEN**

Run: `python -m pytest -q test/interface/test_3d_source_provenance.py`
Expected: PASS.

**Step 5: Commit**

```bash
git add manifests compat/foxy/scan_planner scripts/3d_nav \
  src/Go2_navigation/go2_3d_nav_bringup test/test_pct_offline_contract.py \
  test/interface/test_3d_source_provenance.py
git commit -m "build: freeze pct and scan production sources"
```

### Task 2: Add the immutable 3D map bundle transaction

**Files:**
- Modify: `scripts/map_bundle.py`
- Modify: `test/interface/test_map_bundle.py`
- Modify: `docs/mapping.md`

**Step 1: Add failing 3D bundle tests**

Create fixtures containing `MID360.pcd`, `tomogram.pickle`, `tomogram_metadata.json`, `pct_native_manifest.json`, `global_preview.json`, and `generation.log`. Assert that:

```python
manifest = create_3d_manifest(staging, bundle_id="site-20260812-001")
assert manifest["schema_version"] == 2
assert set(manifest["files"]) == REQUIRED_3D_FILES
assert promote_3d(staging, maps_root)["active_bundle"] == "site-20260812-001"
```

Add negative tests for missing/empty files, bad SHA, symlinks, path traversal, duplicate bundle IDs, cross-device partial promotion and injected failures before `active.json` replacement. With an injected durability helper, assert the exact file/staging/bundles/active/maps `fsync` order. The old active record must remain byte-for-byte unchanged whenever failure occurs before pointer replacement; after replacement, startup revalidation must either accept the fully durable bundle or fail closed without selecting an unverified fallback.

**Step 2: Verify RED**

Run: `python -m pytest -q test/interface/test_map_bundle.py -k 3d`
Expected: FAIL because schema 2 and `promote_3d` do not exist.

**Step 3: Implement the minimum transaction**

- Add schema-2 creation/validation without weakening schema-1 validation yet.
- `fsync` every generated file and the staging directory, then move the validated directory to `maps/bundles/<bundle_id>` and `fsync` the bundles directory.
- Write `active.json.tmp`, `fsync`, `os.replace` it to `active.json`, then `fsync` the maps directory. On Linux use a directory file descriptor with `O_DIRECTORY`; inject the durability helper in tests so unsupported Windows directory handles do not weaken the production contract.
- Store only relative paths and hashes in manifests.
- Refuse to overwrite an existing immutable bundle.
- On startup, revalidate the active pointer and all bound hashes; if validation fails, do not guess that the last rename was durable.

**Step 4: Verify GREEN and regression**

Run:

```bash
python -m pytest -q test/interface/test_map_bundle.py
python scripts/map_bundle.py validate maps
```

Expected: all tests pass; the current schema-1 map remains valid during migration.

**Step 5: Commit**

```bash
git add scripts/map_bundle.py test/interface/test_map_bundle.py docs/mapping.md
git commit -m "feat: add atomic 3d map bundles"
```

### Task 3: Split PCT Tomogram build from route queries

**Files:**
- Create: `scripts/3d_nav/pct_runtime.py`
- Create: `scripts/3d_nav/pct_build_tomogram.py`
- Create: `scripts/3d_nav/pct_plan_route.py`
- Create: `scripts/3d_nav/validate_pct_bundle.py`
- Create: `test/test_pct_build_contract.py`
- Create: `test/test_pct_plan_contract.py`

**Step 1: Write failing pure-contract tests**

Use fake `tomogram`, `planner_wrapper`, NumPy/Open3D/CuPy modules so Windows tests never require CUDA. Assert:

```python
build_result = build_tomogram(request)
assert build_result["status"] == "ready"
assert build_result["pcd_sha256"] == sha256(pcd)
assert build_result["tomogram"]["sha256"] == sha256(tomogram)

route = plan_route(active_bundle, start=[0.0, 0.0], goal=[1.0, 0.0])
assert route["status"] == "reachable"
assert route["bundle_sha256"] == active_bundle.manifest_sha256
```

Add failures for a mutable PCT native closure, nonempty output directory, missing CUDA metadata, wrong PCT commit, Tomogram hash mismatch, NaN/Inf, out-of-bounds layers, stale bundle SHA, unreachable goals and cancellation.

**Step 2: Verify RED**

Run: `python -m pytest -q test/test_pct_build_contract.py test/test_pct_plan_contract.py`
Expected: FAIL because the production PCT commands do not exist.

**Step 3: Implement shared runtime and two CLIs**

- Reuse the proven import, coordinate conversion, native closure and hashing logic from `pct_offline_driver.py`.
- `pct_build_tomogram.py` calls `Tomogram.point2map` once and never accepts a navigation goal.
- `pct_plan_route.py` loads an existing bound Tomogram and invokes `TomogramPlanner` without rebuilding it.
- Both commands emit exactly one JSON result on stdout; detailed output goes to an explicit log file.
- Use temporary files plus `os.replace`; set `sys.dont_write_bytecode = True`.
- Handle `SIGINT`/`SIGTERM` and return a distinct cancelled status.

**Step 4: Verify GREEN**

Run:

```bash
python -m pytest -q test/test_pct_build_contract.py test/test_pct_plan_contract.py
python -m pytest -q test/test_pct_offline_contract.py
```

Expected: all tests pass, including the existing smoke contract after adapting it to the shared runtime.

**Step 5: Commit**

```bash
git add scripts/3d_nav/pct_runtime.py scripts/3d_nav/pct_build_tomogram.py \
  scripts/3d_nav/pct_plan_route.py scripts/3d_nav/validate_pct_bundle.py \
  test/test_pct_build_contract.py test/test_pct_plan_contract.py test/test_pct_offline_contract.py
git commit -m "feat: separate pct tomography and route planning"
```

### Task 4: Make mapping finish build and activate a Tomogram

**Files:**
- Modify: `src/Go2_web_console/go2_web_console/mapping_service.py`
- Modify: `src/Go2_web_console/test/test_mapping_service.py`
- Modify: `src/Go2_web_console/config/console.yaml`

**Step 1: Write failing state and failure-atomicity tests**

Inject a fake subprocess runner and clock. Assert the exact progression:

```python
assert manager.status()["phase"] == "idle"
await manager.start()
assert manager.status()["phase"] == "mapping"
result = await manager.stop_build_and_activate()
assert result["phase"] == "nav_ready_pending"
assert result["active_bundle"] == "MID360_web_20260812_120000"
```

Test concurrent calls, save failure, PCD below minimum size, PCT timeout, malformed JSON, validator failure, cancellation and promotion failure. In every failure, the previous `active.json` remains unchanged and no navigation start callback runs.

**Step 2: Verify RED**

Run: `python -m pytest -q src/Go2_web_console/test/test_mapping_service.py`
Expected: FAIL for missing phases and `stop_build_and_activate`.

**Step 3: Implement the minimum orchestration**

- Replace `convert_latest()` with `stop_build_and_activate()`; keep a temporary compatibility alias only until Task 8 updates all callers.
- Save PCD, stop only processes owned by the mapping manager, create a fresh staging directory, invoke PCT build with a timeout, validate, promote, then call an injected navigation-start callback.
- Expose phase, percent/stage text, active bundle, elapsed time and last error in `status()`.
- Never delete failed staging automatically; move it under a bounded diagnostics directory for review.

**Step 4: Verify GREEN**

Run: `python -m pytest -q src/Go2_web_console/test/test_mapping_service.py`
Expected: PASS.

**Step 5: Commit**

```bash
git add src/Go2_web_console/go2_web_console/mapping_service.py \
  src/Go2_web_console/test/test_mapping_service.py src/Go2_web_console/config/console.yaml
git commit -m "feat: build pct tomogram after mapping"
```

### Task 5: Add a production SCAN launch with an explicit freeze gate

**Files:**
- Modify: `src/Go2_navigation/go2_3d_nav_bringup/CMakeLists.txt`
- Modify: `src/Go2_navigation/go2_3d_nav_bringup/package.xml`
- Create: `src/Go2_navigation/go2_3d_nav_bringup/launch/scan_navigation.launch.py`
- Create: `src/Go2_navigation/go2_3d_nav_bringup/config/scan_navigation.yaml`
- Create: `src/Go2_navigation/go2_3d_nav_bringup/test/test_scan_navigation_contract.py`

**Step 1: Write the failing launch contract**

Assert the launch starts exactly `scan_planner_node` and `closed_loop_controller`, uses `fsm.navi_mode: 3`, remaps PCT input to `/go2_3d_nav/initial_path`, publishes B-spline telemetry, and publishes navigation velocity only to `/cmd_vel`. Assert it starts no Nav2, simulator, Unitree, UDP or direct DDS process.

Require `production_mode:=true` and `start_frozen:=true`; a missing production acknowledgement or `start_frozen:=false` must make launch construction fail before nodes start. Test that controller/planner restart returns to frozen and that no latched authorization is stored inside SCAN.

**Step 2: Verify RED**

Run: `python -m pytest -q src/Go2_navigation/go2_3d_nav_bringup/test/test_scan_navigation_contract.py`
Expected: FAIL because the package/launch is absent.

**Step 3: Implement the minimum launch**

- Extend the proven shadow package imported in Task 1; keep shadow and production launch contracts separate.
- Add only the production launch/config; do not modify vendored SCAN algorithms in this task.
- Start the closed-loop controller frozen.
- Subscribe to freeze with reliable, transient-local, keep-last-one QoS while retaining an internal default-frozen initialization; a missing publisher or disconnect never implies permission to move.
- Centralize Go2 speed, acceleration, body envelope and freshness limits in `scan_navigation.yaml`.

**Step 4: Verify GREEN and Foxy build**

Run locally: `python -m pytest -q src/Go2_navigation/go2_3d_nav_bringup/test`
Run in the Foxy staging environment:

```bash
colcon build --merge-install --packages-up-to go2_3d_nav_bringup
colcon test --packages-select go2_3d_nav_bringup --event-handlers console_direct+
colcon test-result --verbose
```

Expected: build and tests pass; no node is launched by the test.

**Step 5: Commit**

```bash
git add src/Go2_navigation/go2_3d_nav_bringup
git commit -m "feat: add gated scan production launch"
```

### Task 6: Add a default-deny navigation authorization gate to the existing sender

**Files:**
- Modify: `src/Go2_control_gateway/go2_control_gateway/sender_core.py`
- Modify: `src/Go2_control_gateway/go2_control_gateway/udp_sender_node.py`
- Modify: `src/Go2_control_gateway/config/udp_sender.yaml`
- Modify: `src/Go2_control_gateway/test/test_sender_core.py`
- Modify: `src/Go2_control_gateway/test/test_udp_sender_adapter.py`

**Step 1: Write failing independent-gate tests**

Assert that nonzero `/cmd_vel` is rejected until `authorize_navigation(goal_id, bundle_sha, ttl)` succeeds. The authorization must be finite, short-lived, bound to the current goal/bundle and cleared by e-stop, manual takeover, cancel, process initialization or explicit revoke.

Add restart/loss tests proving sender safety does not depend on SCAN receiving a freeze message:

```python
assert not core.update_nav_cmd(0.2, 0.0, 0.0)
assert core.authorize_navigation("goal-7", "a" * 64, ttl_sec=0.5)
assert core.update_nav_cmd(0.2, 0.0, 0.0)
clock.advance(0.51)
assert core.selected_velocity() == (0.0, 0.0, 0.0)
assert core.active_source == "idle"
```

Test a lost/reordered authorization heartbeat, wrong goal or bundle, duplicate publisher condition, SCAN restart, coordinator restart, stale ACK and e-stop. Zero commands remain accepted for fail-safe stopping even without authorization.

**Step 2: Verify RED**

Run:

```bash
python -m pytest -q src/Go2_control_gateway/test/test_sender_core.py \
  src/Go2_control_gateway/test/test_udp_sender_adapter.py
```

Expected: FAIL because navigation is currently inferred from Nav2 state and has no goal/bundle TTL authorization.

**Step 3: Implement the minimum sender gate**

- Add pure-core authorization/revoke/heartbeat methods using the injected monotonic clock.
- Add fixed ROS services or a small fixed command topic used only by the local 3D coordinator; do not expose them through browser rosbridge.
- Use reliable, keep-last-one ROS QoS for authorization commands, but still treat process start and missing/expired heartbeat as unauthorized. QoS delivery is not the safety guarantee; TTL expiry in `SenderCore` is.
- Include authorized goal, bundle SHA and remaining TTL in the existing sender status JSON.
- Remove Nav2 action-status inference only after the new tests are green.

**Step 4: Verify GREEN and gateway regression**

Run: `python -m pytest -q src/Go2_control_gateway/test`
Expected: all sender/gateway Python tests pass.

**Step 5: Commit**

```bash
git add src/Go2_control_gateway/go2_control_gateway \
  src/Go2_control_gateway/config/udp_sender.yaml src/Go2_control_gateway/test
git commit -m "feat: require ttl navigation authorization"
```

### Task 7: Extend the existing ROS adapter for PCT paths and SCAN safety

**Files:**
- Modify: `src/Go2_web_console/go2_web_console/ros_adapter.py`
- Modify: `src/Go2_web_console/test/test_ros_adapter_compat.py`

**Step 1: Write failing adapter tests**

With fake ROS message classes, assert:

- `publish_pct_path(goal_id, points, bundle_sha)` emits one `nav_msgs/Path` in `map` with finite stamped poses;
- `set_scan_frozen(True)` publishes the freeze signal before requesting navigation zero;
- `authorize_navigation(goal_id, bundle_sha)` and `revoke_navigation()` call only the fixed local sender authorization interface introduced in Task 6;
- a stale goal ID, empty path, nonfinite point, wrong bundle SHA or missing TF is rejected;
- the adapter no longer creates `NavigateToPose` or `NavigateThroughPoses` clients.

**Step 2: Verify RED**

Run: `python -m pytest -q src/Go2_web_console/test/test_ros_adapter_compat.py`
Expected: FAIL for the missing PCT/SCAN methods.

**Step 3: Implement the minimum adapter**

- Add fixed publishers for `/go2_3d_nav/initial_path` and `/go2_3d_nav/execution_frozen`. Freeze uses reliable, transient-local, keep-last-one QoS; SCAN controller itself also starts frozen, so delivery history is not the only safety boundary.
- On adapter startup and shutdown, revoke sender navigation authorization and request freeze before any path operation.
- Add read-only subscriptions needed for B-spline/controller health.
- Remove Nav2 action imports and action clients.
- Keep manual command, posture and emergency service adapters unchanged.

**Step 4: Verify GREEN**

Run: `python -m pytest -q src/Go2_web_console/test/test_ros_adapter_compat.py`
Expected: PASS.

**Step 5: Commit**

```bash
git add src/Go2_web_console/go2_web_console/ros_adapter.py \
  src/Go2_web_console/test/test_ros_adapter_compat.py
git commit -m "feat: connect pct paths to scan"
```

### Task 8: Replace the Nav2 manager with the PCT/SCAN state machine

**Files:**
- Modify: `src/Go2_web_console/go2_web_console/navigation_service.py`
- Modify: `src/Go2_web_console/test/test_navigation_service.py`

**Step 1: Write failing state-machine tests**

Cover `IDLE`, `STARTING_3D_STACK`, `NAV_READY`, `PREVIEWING`, `GOAL_DRAFT`, `NAVIGATING`, `ARRIVED`, `CANCELLING`, `SAFE_STOP` and `FAULT`. Assert:

```python
await manager.start(active_bundle="site-001")
manager.mark_localized(bundle_sha)
manager.mark_scan_healthy()
assert manager.status()["phase"] == "NAV_READY"

preview = await manager.preview_goal([1.0, 2.0, 0.5])
assert preview["phase"] == "GOAL_DRAFT"
assert ros.frozen and not ros.navigation_authorized

goal = await manager.confirm_goal(
    preview["route_id"], preview["route_sha256"], preview["bundle_sha256"]
)
assert goal["phase"] == "NAVIGATING"
assert ros.published_path.goal_id == goal["goal_id"]
assert ros.navigation_authorized and not ros.frozen
```

Add tests for no control lease, e-stop, stale ACK, wrong map SHA, PCT timeout/unreachable, SCAN stale, duplicate `/cmd_vel` publisher, cancellation races, process death, manual takeover and stale result from an older goal.

Use a controllable planner future to change each of lease, e-stop, ACK, localization, SCAN health, active bundle and state generation while preview planning is in flight. A late result may become a visible invalid preview but must never publish a path, authorize sender navigation or unfreeze SCAN. Repeat the state-change tests between confirmation's first check and final transition; every case must revoke authorization and remain zero.

**Step 2: Verify RED**

Run: `python -m pytest -q src/Go2_web_console/test/test_navigation_service.py`
Expected: FAIL because the manager still owns FAST-LIO/Nav2 processes.

**Step 3: Implement the minimum state machine**

- Keep the public class name `NavigationManager` to minimize server churn.
- Replace Nav2 checks/processes with active bundle, FAST-LIO localization, TF, PCT and SCAN checks.
- Spawn only processes owned by this manager; never start/stop Livox, sender or robot gateway.
- Start SCAN frozen and sender navigation unauthorized; enter `NAV_READY` only after all checks.
- Preview planning never publishes to SCAN and never authorizes movement. Cache the validated route under a random `route_id` with route SHA, bundle SHA, target, state generation and a short expiry.
- Confirmation reacquires the operation lock, checks the exact cached hashes/target/expiry, then reruns the complete lease/e-stop/ACK/localization/SCAN/map/zero-speed gate. Immediately before transition, verify state generation once more; then publish the path while frozen, authorize the sender for the bound goal/bundle and finally unfreeze.
- Refresh sender authorization with a short TTL only while `NAVIGATING`; any refresh failure enters `SAFE_STOP`.
- On every cancel/fault path: increment state generation → invalidate route/goal IDs → revoke sender authorization → freeze SCAN → request navigation zero → terminate owned work if required.

**Step 4: Verify GREEN**

Run: `python -m pytest -q src/Go2_web_console/test/test_navigation_service.py`
Expected: PASS.

**Step 5: Commit**

```bash
git add src/Go2_web_console/go2_web_console/navigation_service.py \
  src/Go2_web_console/test/test_navigation_service.py
git commit -m "feat: coordinate pct scan navigation states"
```

### Task 9: Update authenticated HTTP APIs and mapping-to-navigation handoff

**Files:**
- Modify: `src/Go2_web_console/go2_web_console/console_server.py`
- Modify: `src/Go2_web_console/go2_web_console/console_core.py`
- Modify: `src/Go2_web_console/test/test_console_http.py`
- Modify: `src/Go2_web_console/test/test_console_core.py`
- Modify: `src/Go2_web_console/test/test_readonly_rosbridge.py`

**Step 1: Write failing HTTP/security tests**

Assert that ending mapping calls the automatic Tomogram workflow and starts the 3D stack only after activation. Both preview and confirmation mutations require authentication, CSRF and the current control lease. Preview requires `NAV_READY`, contains finite `x/y/z` plus Tomogram layer, and cannot unfreeze or authorize movement. Confirmation must send the exact unexpired `route_id`, route SHA and bundle SHA returned by preview.

Retain tests proving `/ws/ros` rejects publish/service/action frames and add forbidden strings for Nav2 action operations.

**Step 2: Verify RED**

Run:

```bash
python -m pytest -q src/Go2_web_console/test/test_console_http.py \
  src/Go2_web_console/test/test_console_core.py \
  src/Go2_web_console/test/test_readonly_rosbridge.py
```

Expected: FAIL because the endpoints still call Nav2 and 2D conversion.

**Step 3: Implement the minimum API change**

- Keep the existing endpoint URLs where practical.
- Change `/api/mapping/stop` to save, build, activate and start the 3D stack; remove `/api/mapping/convert` after the frontend migration.
- Add `POST /api/navigation/goal/preview` for plan-only output and route `POST /api/navigation/goal` to confirmation of that exact cached route. Route waypoints and cancel to the 3D manager using the same preview/hash rules.
- Return stable machine codes such as `tomogram_building`, `navigation_ready`, `goal_unreachable`, `scan_stale` and `safe_stop`.
- Ensure logout/lease expiry invokes the chosen default: cancel and safe stop.

**Step 4: Verify GREEN and backend regression**

Run: `python -m pytest -q src/Go2_web_console/test`
Expected: all Web backend tests pass.

**Step 5: Commit**

```bash
git add src/Go2_web_console/go2_web_console src/Go2_web_console/test
git commit -m "feat: expose guarded pct scan workflow"
```

### Task 10: Add the frontend 3D status model and deterministic fixture

**Files:**
- Modify: `src/Go2_web_console/frontend/src/api/consoleClient.ts`
- Modify: `src/Go2_web_console/frontend/src/api/consoleClient.test.ts`
- Create: `src/Go2_web_console/frontend/src/types/ThreeDNavigation.ts`
- Create: `src/Go2_web_console/frontend/src/fixtures/threeDNavigation.ts`
- Create: `src/Go2_web_console/frontend/src/fixtures/threeDNavigation.test.ts`

**Step 1: Write failing API/model tests**

Define a discriminated union for every state and test that fixture mode returns a matching active bundle SHA for global map, PCT preview route and SCAN path. Reject expired, nonfinite or mismatched data. Test separate `previewGoal()` and `confirmGoal(routeId, routeSha, bundleSha)` requests; confirmation may not synthesize or alter the preview target.

Assert fixture mode makes no `fetch` mutation and opens no WebSocket.

**Step 2: Verify RED**

Run: `npm test -- --run src/api/consoleClient.test.ts src/fixtures/threeDNavigation.test.ts`
Expected: FAIL because the types/fixture are absent.

**Step 3: Implement the minimum model**

- Add typed mapping progress, health strip, active bundle, route and local trajectory records.
- Keep `consoleClient` endpoint paths stable but update request/response types.
- Activate fixture mode only with `?fixture=1`; use a deterministic clock/sequence.

**Step 4: Verify GREEN**

Run: `npm test -- --run`
Expected: all frontend tests pass.

**Step 5: Commit**

```bash
git add src/Go2_web_console/frontend/src/api \
  src/Go2_web_console/frontend/src/types \
  src/Go2_web_console/frontend/src/fixtures
git commit -m "feat: model pct scan console state"
```

### Task 11: Build Global View, Local View, health strip and goal confirmation

**Files:**
- Modify: `src/Go2_web_console/frontend/src/App.tsx`
- Modify: `src/Go2_web_console/frontend/src/App.css`
- Modify: `src/Go2_web_console/frontend/src/components/WorkspaceChrome.tsx`
- Modify: `src/Go2_web_console/frontend/src/components/WorkspaceChrome.css`
- Modify: `src/Go2_web_console/frontend/src/components/MapView.tsx`
- Modify: `src/Go2_web_console/frontend/src/components/MappingPanel.tsx`
- Modify: `src/Go2_web_console/frontend/src/components/NavigationPanel.tsx`
- Modify: `src/Go2_web_console/frontend/src/components/NavigationSystemPanel.tsx`
- Create: `src/Go2_web_console/frontend/src/components/ThreeDHealthStrip.tsx`
- Create: `src/Go2_web_console/frontend/src/components/GoalConfirmation.tsx`
- Create: `src/Go2_web_console/frontend/src/components/threeDConsolePolicy.ts`
- Create: `src/Go2_web_console/frontend/src/components/threeDConsolePolicy.test.ts`

**Step 1: Write failing UI policy tests**

Test pure policy functions before components:

```typescript
expect(canConfirmGoal({ phase: 'GOAL_DRAFT', lease: true, health: healthy, preview })).toBe(true)
expect(canConfirmGoal({ phase: 'GOAL_DRAFT', lease: false, health: healthy, preview })).toBe(false)
expect(viewFor(expiredSnapshot).globalGeometry).toEqual([])
expect(viewFor(mismatchedBundle).blockedReason).toBe('map_version_mismatch')
```

Also assert that `canConfirmGoal` is false until an unexpired preview has matching `route_sha256`, `bundle_sha256` and target fields, and that confirmation submits those immutable fields rather than recomputing a target.

Add a source contract proving the frontend has no `ROSLIB.Topic` publisher, `.publish(`, `/lowcmd`, `/api/sport/request`, `NavigateToPose`, or writable raw rosbridge path.

**Step 2: Verify RED**

Run: `npm test -- --run src/components/threeDConsolePolicy.test.ts`
Expected: FAIL because the policy/components do not exist.

**Step 3: Implement the minimum UI**

- Reuse the existing Three.js point cloud, path, robot and TF layers.
- Render the same scene data through bounded Global and Local view configurations; do not add a second rendering framework.
- Add the eight-item health strip and explicit unavailable/stale states.
- Change mapping completion to one “结束建图并生成 Tomogram” action with progress.
- First goal click creates a draft. Only the confirmation dialog calls the mutation API.
- Preserve manual control, posture, emergency stop, logs and task records.

**Step 4: Verify GREEN, lint and build**

Run:

```bash
npm test -- --run
npm run lint
npm run build
```

Expected: tests/build pass; no new lint errors or warnings.

**Step 5: Commit**

```bash
git add src/Go2_web_console/frontend
git commit -m "feat: add pct scan operator workspace"
```

### Task 12: Remove the active Nav2 and 2D navigation surface

**Files:**
- Delete: `src/Go2_nav2/**`
- Delete: `src/Go2_perception/pcd_to_map/**`
- Delete: `src/Go2_perception/pointcloud_to_laserscan/**`
- Delete: `test/interface/test_nav2_profiles.py`
- Modify: `test/interface/test_project_layout.py`
- Modify: `test/interface/test_bringup_contract.py`
- Modify: `src/Go2_web_console/test/test_repository_contract.py`
- Modify: `src/Go2_web_console/frontend/src/constants/layerConfigs.ts`
- Modify/remove: 2D occupancy/map-editor-only frontend components and tests after confirming no 3D consumer imports them.

**Step 1: Write the failing absence contract**

Assert that production source and launch files contain none of:

```text
go2_nav2
nav2_bringup.launch.py
planner_server
controller_server
bt_navigator
/navigate_to_pose
/navigate_through_poses
NavigateToPose
NavigateThroughPoses
nav2_msgs
navfn
dwb
rpp
costmap
map_server
amcl
pcd_to_map
pointcloud_to_laserscan
```

Allow those terms only in history/design/backup documentation and negative tests.

**Step 2: Verify RED**

Run: `python -m pytest -q test/interface/test_project_layout.py src/Go2_web_console/test/test_repository_contract.py`
Expected: FAIL because Nav2/2D packages still exist.

**Step 3: Remove only superseded code**

- Delete the three packages and their active imports/configuration.
- Delete 2D map conversion/import/editor UI that has no 3D use.
- Keep generic point cloud, path, robot, TF and grid rendering.
- Keep manual control and UDP sender/gateway unchanged.
- Limit this task's absence contract to package manifests, Web backend/frontend imports and generated Web assets. Bringup shell references are removed and tested in Task 12 so every intermediate commit remains testable.

**Step 4: Verify GREEN and search**

Run:

```bash
python -m pytest -q test/interface/test_project_layout.py src/Go2_web_console/test
rg -ni "go2_nav2|nav2_bringup|Navigate(ToPose|ThroughPoses)|/navigate_(to_pose|through_poses)|nav2_msgs|navfn|dwb|rpp|costmap|map_server|amcl|pcd_to_map|pointcloud_to_laserscan" \
  src/Go2_web_console
```

Expected: tests pass; deleted package paths are absent, and remaining matches are only intentional negative contracts.

**Step 5: Commit**

```bash
git add -A src/Go2_nav2 src/Go2_perception src/Go2_web_console test
git commit -m "refactor: remove nav2 and 2d navigation runtime"
```

### Task 13: Replace bringup, checks and operator documentation

**Files:**
- Modify: `scripts/start_navigation.sh`
- Modify: `scripts/start_mapping.sh`
- Modify: `scripts/check_system.sh`
- Modify: `scripts/stop_all.sh`
- Modify: `src/Go2_bringup/start_navigation.sh`
- Modify: `src/Go2_bringup/start_mapping.sh`
- Modify: `src/Go2_bringup/check_system.sh`
- Modify: `src/Go2_bringup/stop_all.sh`
- Modify: `docs/architecture.md`
- Modify: `docs/deployment.md`
- Modify: `docs/mapping.md`
- Modify: `docs/operations.md`
- Modify: `docs/troubleshooting.md`
- Modify: `README.md`
- Modify: `docs/DEVELOPMENT_LOG.md`
- Modify: `test/interface/test_bringup_contract.py`

**Step 1: Write failing script contracts**

Assert the stable entry points start/check/stop PCT/SCAN and never reference Nav2 or 2D maps. `check_system.sh` must validate active bundle hash, TF, PCT runtime, SCAN nodes, frozen state, `/cmd_vel` publisher count, sender/gateway ACK and e-stop.

**Step 2: Verify RED**

Run: `python -m pytest -q test/interface/test_bringup_contract.py`
Expected: FAIL because scripts still describe/start Nav2.

**Step 3: Implement scripts and docs**

- Keep root scripts as the only operator shell entry points.
- Do not make installation scripts enable or restart services automatically.
- Document map generation progress, target confirmation, cancellation, safe stop and rollback.
- Update the development log with actual commits/tests only.

**Step 4: Verify GREEN**

Run:

```bash
python -m pytest -q test/interface
bash -n scripts/*.sh src/Go2_bringup/*.sh
git diff --check
```

Expected: all tests/syntax checks pass.

**Step 5: Commit**

```bash
git add README.md docs scripts src/Go2_bringup test/interface
git commit -m "docs: switch operations to pct scan navigation"
```

### Task 14: Full local verification and fixture screenshots

**Files:**
- Create: `docs/verification-report-pct-scan-web-console.md`
- Create: `src/Go2_web_console/docs/screenshots/pct-scan-fixture-desktop.png`
- Create: `src/Go2_web_console/docs/screenshots/pct-scan-fixture-narrow.png`
- Modify: `docs/DEVELOPMENT_LOG.md`

**Step 1: Run all local automated checks from a clean tree**

```bash
python -m pytest -q test/interface src/Go2_control_gateway/test src/Go2_web_console/test test/test_pct_build_contract.py test/test_pct_plan_contract.py
cd src/Go2_web_console/frontend
npm test -- --run
npm run lint
npm run build
cd ../../../
git diff --check
git status --short
```

Expected: all tests and builds pass; lint has no new warnings; only intended source/docs/generated production assets are modified.

**Step 2: Run the fixture UI**

Serve the built Web app locally and open `/?fixture=1`. Verify Global View, Local View, health strip, mapping progress and goal confirmation without ROS or mutation requests.

**Step 3: Capture screenshots**

Use browser automation at one desktop and one narrow viewport. Save the two named PNGs and visually inspect them for clipped controls, unreadable status, stale geometry and accidental Nav2/2D labels.

**Step 4: Perform focused security searches**

```bash
rg -n "ROSLIB\.Topic|\.publish\(|/lowcmd|/api/sport/request|NavigateToPose" src/Go2_web_console/frontend/src
rg -ni "go2_nav2|nav2_bringup|Navigate(ToPose|ThroughPoses)|/navigate_(to_pose|through_poses)|nav2_msgs|navfn|dwb|rpp|costmap|map_server|amcl|planner_server|controller_server|bt_navigator|pcd_to_map|pointcloud_to_laserscan" src scripts
```

Expected: no writable browser ROS path and no active Nav2 runtime references.

**Step 5: Record evidence and commit**

Write exact command outputs, versions, known warnings and the statement “Jetson service cutover and physical motion not yet performed” into the verification report/log.

```bash
git add docs src/Go2_web_console/docs/screenshots src/Go2_web_console/go2_web_console/web
git commit -m "test: verify pct scan web console locally"
```

### Task 15: Jetson staging, closed-loop commissioning and controlled cutover

**Files:**
- Create during execution: `docs/verification-report-pct-scan-jetson.md`
- Modify during execution: `docs/DEVELOPMENT_LOG.md`
- Do not commit site maps, bags, credentials, binary Tomograms or build trees.

This task is not authorized by approval of this document or by implementation of Tasks 1–14. It requires a new, explicit user authorization for Jetson staging/service cutover and a physically present operator. Until then, stop after Task 14 and report the exact commissioning commands for review.

**Step 1: Require the field gate**

Do not continue unless an operator is physically present with clear space, e-stop access, sufficient battery, secure sensor mounts and permission for low-speed motion. Record the source commit and planned rollback release.

**Step 2: Back up Jetson state read-only first**

Capture current service unit contents/status, active workspace commit/diff, PCT/SCAN source commits and local diffs, map manifests, network routes and hashes. Export the existing Jetson PCT diff as a reviewable compatibility patch and bind it to the runtime manifest before assuming a clean upstream checkout is equivalent. Copy backups to a timestamped directory outside the active workspace. Do not stop services yet.

**Step 3: Stage and build without service cutover**

Copy the candidate to `/home/nvidia/Go2_Nav_ws_staging/<commit>-<timestamp>/`, fetch pinned third-party sources, apply the recorded Foxy patches, and build in a separate install prefix. Run Python tests, SCAN colcon tests, PCT native-closure validation and frontend static serving from staging.

**Step 4: Run zero-motion gates**

- Stop only the old navigation process through its normal operator entry point.
- Keep SCAN frozen and prove all navigation velocity is zero.
- Verify Nav2/action/lifecycle absence and `/cmd_vel` ownership.
- Verify sender/gateway ACK, e-stop and watchdog behavior.
- Run one existing PCD through Tomogram build and `4 reachable + 1 unreachable`; bind all results to hashes.
- Replay the frozen SCAN bag three times and check telemetry thresholds.

If any gate fails, restore the old release and stop.

**Step 5: Run controlled low-speed motion**

With an operator holding the e-stop, execute separate short cases for start, cancel, manual takeover, obstacle stop, localization loss and ACK loss. Do not combine first-time failure injections. Record commanded/measured timing and ensure every failure reaches zero speed within the approved threshold.

**Step 6: Validate the required onsite workflow**

Build a fresh small map, click “结束建图并生成 Tomogram”, verify automatic transition to `NAV_READY` with zero speed, select and confirm a short target, then complete the route under controlled conditions.

**Step 7: Cut over or roll back**

Only after all evidence passes, update the active release pointer/service unit using the documented atomic deployment mechanism and restart the existing console/navigation responsibilities. If any post-start check fails, restore the saved unit/release and active map pointer.

**Step 8: Record and commit evidence**

Record exact hashes, commands, pass/fail results, timings, service state and rollback result without credentials or site data.

```bash
git add docs/verification-report-pct-scan-jetson.md docs/DEVELOPMENT_LOG.md
git commit -m "test: record pct scan jetson commissioning"
```

## Completion criteria

The branch is complete only when:

- all local and Foxy builds/tests pass;
- fixture screenshots are reviewed;
- Nav2 and 2D runtime code are absent from active production paths;
- a new site PCD produces a validated Tomogram on Jetson and atomically becomes active;
- `NAV_READY` never causes motion;
- an operator previews a hash-bound PCT route, confirms that exact route, and only then drives SCAN through the existing sender/gateway chain;
- expired/missing sender navigation authorization independently rejects nonzero `/cmd_vel`, even if freeze delivery fails or SCAN restarts;
- cancel, manual takeover, e-stop, stale sensor, lost localization and stale ACK all stop deterministically;
- Jetson staging/cutover evidence and rollback instructions are committed.

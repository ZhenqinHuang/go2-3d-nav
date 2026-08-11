# FAST-LIO Foxy stationary-capture patches

Source: `https://github.com/Ericsii/FAST_LIO_ROS2.git` at exact upstream commit
`2fffc570a25d0df172720bac034fbdb6a13d2162`.

## Provenance

The active Jetson checkout `/home/nvidia/ws_fastlio2/src/FAST_LIO_ROS2` was
audited read-only. Its only semantic source change against the pinned commit is
the Foxy service callback change frozen in `0001-foxy-trigger-request.patch`:

```diff
-std_srvs::srv::Trigger::Request::ConstSharedPtr
+std_srvs::srv::Trigger::Request::SharedPtr
```

The unrelated `rviz/fastlio.rviz` edits, line-ending noise and all build
products are deliberately excluded. The patch does not change topics, frames,
TF ownership or map-save behavior.

## Capture contract

`0002-capture-no-write.patch` forces `runtime_pos_log_enable=false`; YAML or CLI
overrides cannot enable it in this capture-only binary. `pos_log.txt`,
`mat_pre.txt`, `mat_out.txt`, `dbg.txt` and `fast_lio_time_log.csv` are never
opened or truncated. Every upstream logging handle is also null/open-state
guarded as defense in depth. The patch makes the capture defaults `pcd_save_en=false`,
`map_en=false`, `path_en=false` and `effect_map_en=false`, then forces those
four values off after parameter loading. `/cloud_registered`,
`/cloud_registered_body`, `/Odometry` and FAST-LIO's existing
`camera_init -> body` TF remain enabled.

The force-off is intentional: this binary is only for a stationary capture and
must reject a YAML or CLI attempt to enable active map writes, runtime file
logging or unnecessary map/path/effect publications.

## Build boundary

Run `scripts/3d_nav/build_fastlio_capture_staging.sh` only from a fresh
`/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*` archive. The script
creates a new pinned clone under that staging tree, verifies the clean upstream
state and exact patch hashes, commits each patch locally so the patched source
is clean, and uses independent colcon build/install/log directories.

The builder rejects symlinked path components, serializes builds with a private
lock, works in a mode-0700 temporary directory and atomically publishes a new
success or failure manifest. In that private run it clones Livox ROS Driver 2
at `13eb05e4e6dd7a765b934d0c5fd6236676a57b49`, applies only the pinned MID360s
network patch, and independently builds a Foxy Livox underlay. FAST-LIO is then
built by sourcing Foxy and that staging underlay. The active Livox workspace is
never read or sourced.

The pinned Livox source tree, materialized ROS2 build inputs, complete install
prefix, SDK2 inputs and both driver and FAST-LIO `ldd` closures are recorded
with resolved paths, sizes and SHA-256 identities. Source, build inputs, SDK2
and installed underlay must remain byte-identical through the FAST-LIO build.
Build and `ldd` checks use a private mode-0700 home, `LC_ALL=C`, and disabled
user CMake package registries.

Pass the bundle's canonical v2 sidecar explicitly with
`--source-provenance /absolute/path/to/source-provenance.json`; the builder
never guesses a sibling path. The common `feasibility_provenance.py
validate-source` command rehashes the archive, its complete member closure and
the extracted source, including this builder, both FAST-LIO patches and the
Livox network patch. All Git operations run with a fixed path and empty
environment, while clone/apply diagnostics and observed patch hashes are
retained. Finalization
rechecks the artifact parent's owner, mode and inode, releases the private lock,
writes exactly one final manifest with a gate-specific phase and reason, then
rechecks the parent before promoting the whole run directory without
replacement. A finalization error can never be reported as success.

It never edits or builds the active workspace. No ROS node or driver is
started, and no package is installed with apt.

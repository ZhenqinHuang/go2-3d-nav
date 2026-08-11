# Go2 registration feasibility probe

This package is a standalone file-to-file probe. It does not initialize ROS,
publish topics, own TF, or send motion commands. It produces only a candidate
registration transform for later evaluation by `fast_lio_localization_ros2`.

Every transform is `T_target_source` and maps **source -> target**. It is not a
`map -> odom` publication or ownership claim.

The coarse stage uses KISS-Matcher. Its pinned API exposes validity, inlier
counts and timing, but no fitness value, so `coarse_fitness` is JSON `null`.
The fine stage uses small_gicp. `fine_error` is its raw optimizer error and
`fine_fitness` is `optimizer error / num_inliers`; it is unit/model dependent
and **not Euclidean RMSE**. Pose accuracy is evaluated separately against a
trusted source-to-target transform.

The CLI reads two PCD files and writes exactly one JSON line to stdout:

```bash
registration_probe --source scan.pcd --target map.pcd \
  --initial-pose 1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1
```

All acceptance thresholds are explicit CLI flags and are copied verbatim into
the JSON `thresholds` object. This program is offline/shadow-only.

## Real 20-case gate manifest

The evaluator accepts JSON-compatible YAML only after validating provenance:

```json
{
  "transform_direction": "source_to_target",
  "target": "target_map.pcd",
  "target_sha256": "1111111111111111111111111111111111111111111111111111111111111111",
  "dataset": {
    "kind": "real",
    "representative": true,
    "source_manifest": "recorded-data-manifest.json",
    "source_manifest_sha256": "2222222222222222222222222222222222222222222222222222222222222222",
    "ground_truth_provenance": "validated_tf"
  },
  "cases": [
    {
      "case_id": "room_forward_01",
      "source_id": "bag_sha256_and_timestamp_01",
      "is_synthetic": false,
      "source": "source_01.pcd",
      "source_sha256": "0000000000000000000000000000000000000000000000000000000000000001",
      "T_target_source": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    }
  ]
}
```

These labels are **auditable assertions**, not proof by themselves: the source
manifest is an actual relative regular file, and it and the ground-truth records
must exist in runtime artifacts and survive review. The target, source manifest,
all sources, and the exact probe binary are SHA-256 checked before execution.
The output records their identities (including the probe SHA-256) and the exact
effective CLI thresholds; a probe result with a different transform direction
or thresholds fails that case. `cases_sha256` binds every result and summary to
the exact cases-file bytes. Every result also records `expected_T_target_source`
and the actual `initial_pose` used (identity when omitted); summary validation
rejects either transform if it differs from the manifest. Probe success also
requires exit code zero. Results are replaced atomically only after all cases
and summary validation complete, and output/input collisions are rejected.

The real-data gate remains pending until 20 unique representative artifacts and
their independent ground truth are collected; synthetic smoke results cannot
satisfy it. Hashes prevent duplicate/substituted inputs but **do not prove representativeness**
or ground-truth quality.

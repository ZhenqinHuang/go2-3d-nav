import hashlib
import importlib.util
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src/Go2_navigation/go2_registration_probe"
PACKAGE_XML = PACKAGE / "package.xml"
HEADER = PACKAGE / "include/go2_registration_probe/registration_pipeline.hpp"
IMPLEMENTATION = PACKAGE / "src/registration_pipeline.cpp"
CLI = PACKAGE / "src/registration_probe.cpp"
CPP_TEST = PACKAGE / "test/test_registration_pipeline.cpp"
README = PACKAGE / "README.md"
BUILD_SCRIPT = ROOT / "scripts/3d_nav/build_registration_probe.sh"
RUN_SCRIPT = ROOT / "scripts/3d_nav/run_registration_smoke.sh"
GENERATOR = ROOT / "scripts/3d_nav/generate_registration_smoke.py"
EVALUATOR = ROOT / "scripts/3d_nav/evaluate_registration.py"
SMOKE_VERIFIER = ROOT / "scripts/3d_nav/verify_registration_smoke.py"


def test_package_is_offline_and_exposes_coarse_to_fine_metrics():
    header = HEADER.read_text(encoding="utf-8")
    implementation = IMPLEMENTATION.read_text(encoding="utf-8")
    cli = CLI.read_text(encoding="utf-8")

    assert "registerClouds(" in header
    assert "coarse_converged" in header
    assert "fine_converged" in header
    assert "coarse_time_ms" in header
    assert "fine_time_ms" in header
    assert "coarse_fitness" in header
    assert "fine_fitness" in header
    assert "coarse_inlier_ratio" in header
    assert "fine_inlier_ratio" in header
    assert "rejection_reason" in header
    assert "kiss_matcher::KISSMatcher" in implementation
    assert "small_gicp::align" in implementation
    assert "source_points->size()" in implementation
    assert "T_target_source" in header
    assert "fine_error / static_cast<double>(fine_inliers)" in implementation
    readme = README.read_text(encoding="utf-8")
    assert "source -> target" in readme
    assert "optimizer error / num_inliers" in readme
    assert "not Euclidean RMSE" in readme

    for flag in (
        "--source",
        "--target",
        "--initial-pose",
        "--coarse-voxel-size",
        "--fine-downsampling-resolution",
        "--max-correspondence-distance",
        "--min-coarse-inliers",
        "--min-coarse-inlier-ratio",
        "--min-fine-inliers",
        "--min-fine-inlier-ratio",
        "--num-threads",
        "--max-iterations",
    ):
        assert flag in cli

    combined = header + implementation + cli
    for forbidden in (
        "rclcpp",
        "tf2_ros",
        "TransformBroadcaster",
        "create_publisher",
        "/cmd_vel",
        "map->odom",
    ):
        assert forbidden not in combined


def test_pipeline_enforces_numeric_se3_and_standard_json_boundaries():
    implementation = IMPLEMENTATION.read_text(encoding="utf-8")
    cli = CLI.read_text(encoding="utf-8")
    cmake = (PACKAGE / "CMakeLists.txt").read_text(encoding="utf-8")

    assert "rotation.transpose() * rotation" in implementation
    assert "rotation.determinant()" in implementation
    assert "validRatio" in implementation
    assert "validRegistrationOptions" in implementation
    assert "invalid KISS-Matcher metrics or transform" in implementation
    assert "invalid small_gicp metrics or transform" in implementation
    assert "parseFiniteDouble" in cli
    assert "parsed != text.size()" in cli
    assert "std::isfinite(value)" in cli
    assert "std::numeric_limits<double>::max_digits10" in cli
    for escape in ("case '\\b'", "case '\\f'", "case '\\n'", "case '\\r'", "case '\\t'"):
        assert escape in cli
    assert "\\\\u00" in cli
    for rejected in ("nan", "inf", "-inf", "0.5garbage", "1,0,0,nan"):
        assert rejected in cmake
    rejection_test = (PACKAGE / "test/expect_cli_rejection.cmake").read_text(encoding="utf-8")
    assert "PROBE_RESULT EQUAL 2" in rejection_test
    assert "requires a finite numeric value" in rejection_test


def test_fine_stage_downsamples_before_small_gicp_pointcloud_allocation():
    implementation = IMPLEMENTATION.read_text(encoding="utf-8")

    target_downsample = implementation.index("voxelDownsampleForFine(target")
    target_pointcloud = implementation.index(
        "make_shared<small_gicp::PointCloud>(target_fine)"
    )
    source_downsample = implementation.index("voxelDownsampleForFine(source")
    source_pointcloud = implementation.index(
        "make_shared<small_gicp::PointCloud>(source_fine)"
    )
    assert target_downsample < target_pointcloud
    assert source_downsample < source_pointcloud
    assert "small_gicp::PointCloud(target)" not in implementation
    assert "small_gicp::PointCloud(source)" not in implementation
    assert "small_gicp::preprocess_points" not in implementation
    assert "KISS coarse allocations are released before fine preprocessing" in implementation


def test_package_manifest_uses_an_ament_valid_maintainer_email():
    assert 'email="nvidia@example.com"' in PACKAGE_XML.read_text(encoding="utf-8")


def test_pipeline_is_static_because_pinned_kiss_core_is_not_pic():
    cmake = (PACKAGE / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "add_library(registration_pipeline STATIC" in cmake


def test_synthetic_test_has_required_known_transform_and_accuracy_contract():
    text = CPP_TEST.read_text(encoding="utf-8")

    assert "1664525U" in text
    assert "for (int run = 0; run < 3; ++run)" in text
    assert "M_PI / 6.0" in text
    assert "expected(0, 3) = 1.0" in text
    assert "expected(1, 3) = 0.0" in text
    assert "expected(2, 3) = 0.0" in text
    assert "EXPECT_TRUE(result.coarse_converged)" in text
    assert "EXPECT_TRUE(result.fine_converged)" in text
    assert "EXPECT_LT(translation_error, 0.05)" in text
    assert "EXPECT_LT(yaw_error_deg, 1.0)" in text


def test_build_and_smoke_scripts_are_staging_scoped_and_non_mutating():
    build = BUILD_SCRIPT.read_text(encoding="utf-8")
    run = RUN_SCRIPT.read_text(encoding="utf-8")
    combined = build + run

    assert "/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-" in build
    assert "669fe866b1c612daa3702292571c25dc1bc61c86" in build
    assert "8a2d3734f699c042db74ae61d295b0b928163526" in build
    assert "--packages-select go2_registration_probe" in build
    assert "generate_registration_smoke.py" in run
    assert "verify_registration_smoke.py" in run
    assert "artifacts/3d_nav_feasibility/registration" in run
    assert "registration_build/*/build/*" in run
    assert build.count("status --porcelain --untracked-files=all") >= 2
    assert "Refusing dirty or untracked pinned dependency" in build

    for forbidden in (
        "sudo ",
        "apt install",
        "apt-get install",
        "systemctl",
        "rm -rf",
        "ros2 run",
        "ros2 launch",
        "/cmd_vel",
    ):
        assert forbidden not in combined


def test_evaluator_scores_twenty_cases_without_pyyaml(tmp_path):
    text = EVALUATOR.read_text(encoding="utf-8")
    assert "import yaml" not in text
    assert "json.loads" in text
    assert "REQUIRED_CASES = 20" in text
    assert "REQUIRED_SUCCESSES = 19" in text
    assert "TRANSLATION_LIMIT_M = 0.20" in text
    assert "YAW_LIMIT_DEG = 5.0" in text
    assert "Go2_Nav_ws_staging/3d-nav-feasibility-" in text
    assert "artifacts/3d_nav_feasibility/registration" in text

    spec = importlib.util.spec_from_file_location("evaluate_registration", EVALUATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    first_cases_bytes = b'{"transform_direction":"source_to_target"}\n'
    second_cases_bytes = b'{ "transform_direction":"source_to_target" }\n'
    first_parsed = module.parse_cases_bytes(first_cases_bytes)
    second_parsed = module.parse_cases_bytes(second_cases_bytes)
    assert first_parsed["_cases_sha256"] == hashlib.sha256(first_cases_bytes).hexdigest()
    assert second_parsed["_cases_sha256"] == hashlib.sha256(second_cases_bytes).hexdigest()
    assert first_parsed["_cases_sha256"] != second_parsed["_cases_sha256"]

    identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    manifest = {
        "_cases_sha256": hashlib.sha256(b"exact manifest bytes").hexdigest(),
        "transform_direction": "source_to_target",
        "target": "target_map.pcd",
        "target_sha256": "a" * 64,
        "dataset": {
            "kind": "real",
            "representative": True,
            "source_manifest": "recorded-data-manifest.json",
            "source_manifest_sha256": "b" * 64,
            "ground_truth_provenance": "validated_tf",
        },
        "cases": [
            {
                "case_id": f"case_{index:02d}",
                "source_id": f"submap_{index:02d}",
                "is_synthetic": False,
                "source": f"real/source_{index:02d}.pcd",
                "source_sha256": f"{index + 1:064x}",
                "T_target_source": identity,
                **({"initial_pose": [1, 0, 0, 0.25, 0, 1, 0, 0,
                                      0, 0, 1, 0, 0, 0, 0, 1]} if index == 0 else {}),
            }
            for index in range(20)
        ],
    }
    passing = [
        {
            "case_id": manifest["cases"][index]["case_id"],
            "source_id": manifest["cases"][index]["source_id"],
            "source_sha256": manifest["cases"][index]["source_sha256"],
            "target": manifest["target"],
            "target_sha256": manifest["target_sha256"],
            "source_manifest": manifest["dataset"]["source_manifest"],
            "source_manifest_sha256": manifest["dataset"]["source_manifest_sha256"],
            "probe_sha256": "c" * 64,
            "probe": "registration_build/run/registration_probe",
            "effective_thresholds": {
                "coarse_voxel_size": 0.3,
                "fine_downsampling_resolution": 0.15,
                "max_correspondence_distance": 1.0,
                "min_coarse_inliers": 3,
                "min_coarse_inlier_ratio": 0.01,
                "min_fine_inliers": 20,
                "min_fine_inlier_ratio": 0.05,
                "num_threads": 4,
                "max_iterations": 40,
            },
            "cases_sha256": manifest["_cases_sha256"],
            "expected_T_target_source": manifest["cases"][index]["T_target_source"],
            "initial_pose": module.effective_initial_pose(manifest["cases"][index]),
            "probe_exit_code": 0,
            "probe_success": True,
            "translation_error_m": 0.10,
            "yaw_error_deg": 2.0,
        }
        for index in range(19)
    ]
    failing_case = manifest["cases"][19]
    failing = [{
        "case_id": failing_case["case_id"],
        "source_id": failing_case["source_id"],
        "source_sha256": failing_case["source_sha256"],
        "target": manifest["target"],
        "target_sha256": manifest["target_sha256"],
        "source_manifest": manifest["dataset"]["source_manifest"],
        "source_manifest_sha256": manifest["dataset"]["source_manifest_sha256"],
        "probe_sha256": "c" * 64,
        "probe": "registration_build/run/registration_probe",
        "effective_thresholds": passing[0]["effective_thresholds"],
        "cases_sha256": manifest["_cases_sha256"],
        "expected_T_target_source": failing_case["T_target_source"],
        "initial_pose": module.effective_initial_pose(failing_case),
        "probe_exit_code": 3,
        "probe_success": False,
        "translation_error_m": None,
        "yaw_error_deg": None,
    }]
    results = passing + failing
    summary = module.summarize(results, manifest)
    assert summary["gate_passed"] is True
    assert summary["successful_cases"] == 19
    assert summary["cases_sha256"] == manifest["_cases_sha256"]

    duplicate = {**manifest, "cases": [dict(case) for case in manifest["cases"]]}
    duplicate["cases"][1]["source_id"] = duplicate["cases"][0]["source_id"]
    with pytest.raises(ValueError, match="duplicate source_id"):
        module.summarize(results, duplicate)

    synthetic = {**manifest, "cases": [dict(case) for case in manifest["cases"]]}
    synthetic["cases"][0]["is_synthetic"] = True
    with pytest.raises(ValueError, match="is_synthetic=false"):
        module.summarize(results, synthetic)

    bad_provenance = {**manifest, "dataset": {**manifest["dataset"]}}
    bad_provenance["dataset"]["ground_truth_provenance"] = "synthetic_generator"
    with pytest.raises(ValueError, match="ground_truth_provenance"):
        module.summarize(results, bad_provenance)

    missing_provenance = {**manifest, "dataset": {**manifest["dataset"]}}
    del missing_provenance["dataset"]["source_manifest"]
    with pytest.raises(ValueError, match="source_manifest"):
        module.summarize(results, missing_provenance)

    duplicate_path = {**manifest, "cases": [dict(case) for case in manifest["cases"]]}
    duplicate_path["cases"][1]["source"] = "real/../real/source_00.pcd"
    with pytest.raises(ValueError, match="duplicate normalized source path"):
        module.summarize(results, duplicate_path)

    duplicate_hash = {**manifest, "cases": [dict(case) for case in manifest["cases"]]}
    duplicate_hash["cases"][1]["source_sha256"] = duplicate_hash["cases"][0]["source_sha256"]
    with pytest.raises(ValueError, match="duplicate source_sha256"):
        module.summarize(results, duplicate_hash)

    mismatched = [dict(result) for result in results]
    mismatched[0]["source_sha256"] = "f" * 64
    with pytest.raises(ValueError, match="result identity mismatch"):
        module.summarize(mismatched, manifest)

    cases_mismatch = [dict(result) for result in results]
    cases_mismatch[0]["cases_sha256"] = "f" * 64
    with pytest.raises(ValueError, match="cases_sha256 mismatch"):
        module.summarize(cases_mismatch, manifest)

    transform_mismatch = [dict(result) for result in results]
    transform_mismatch[0]["expected_T_target_source"] = [*identity[:3], 0.1, *identity[4:]]
    with pytest.raises(ValueError, match="expected transform mismatch"):
        module.summarize(transform_mismatch, manifest)

    initial_mismatch = [dict(result) for result in results]
    initial_mismatch[0]["initial_pose"] = identity
    with pytest.raises(ValueError, match="initial pose mismatch"):
        module.summarize(initial_mismatch, manifest)

    nonzero_bypass = [dict(result) for result in results]
    nonzero_bypass[0]["probe_exit_code"] = 3
    nonzero_bypass[0]["probe_success"] = True
    bypass_summary = module.summarize(nonzero_bypass, manifest)
    assert bypass_summary["successful_cases"] == 18
    assert bypass_summary["gate_passed"] is False
    with pytest.raises(ValueError, match="exactly one result"):
        module.summarize(results[:1], manifest)
    with pytest.raises(TypeError):
        module.summarize(results[:1], manifest, required_cases=1, required_successes=1,
                         translation_limit_m=999.0, yaw_limit_deg=999.0)

    artifact_root = tmp_path / "registration"
    cases_dir = artifact_root / "real" / "dataset"
    cases_dir.mkdir(parents=True)
    file_manifest = {**manifest, "cases": [dict(case) for case in manifest["cases"]]}
    for index, case in enumerate(file_manifest["cases"]):
        case["source"] = f"source_{index:02d}.pcd"
        content = f"real cloud {index}".encode()
        (cases_dir / case["source"]).write_bytes(content)
        case["source_sha256"] = hashlib.sha256(content).hexdigest()
    target_content = b"real target cloud"
    (cases_dir / file_manifest["target"]).write_bytes(target_content)
    file_manifest["target_sha256"] = hashlib.sha256(target_content).hexdigest()
    source_manifest_content = b'{"recordings":20}'
    (cases_dir / file_manifest["dataset"]["source_manifest"]).write_bytes(
        source_manifest_content
    )
    file_manifest["dataset"]["source_manifest_sha256"] = hashlib.sha256(
        source_manifest_content
    ).hexdigest()
    build_root = tmp_path / "registration_build"
    probe = build_root / "run" / "registration_probe"
    probe.parent.mkdir(parents=True)
    probe.write_bytes(b"probe binary")
    identities = module.resolve_bound_artifacts(
        file_manifest, cases_dir / "cases.json", artifact_root, probe, build_root
    )
    assert len(identities["sources"]) == 20
    assert identities["probe_sha256"] == hashlib.sha256(b"probe binary").hexdigest()
    (cases_dir / "source_00.pcd").write_bytes(b"substituted")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        module.resolve_bound_artifacts(
            file_manifest, cases_dir / "cases.json", artifact_root, probe, build_root
        )
    (cases_dir / "source_00.pcd").write_bytes(b"real cloud 0")
    (cases_dir / file_manifest["target"]).write_bytes(b"substituted target")
    with pytest.raises(ValueError, match="target SHA-256 mismatch"):
        module.resolve_bound_artifacts(
            file_manifest, cases_dir / "cases.json", artifact_root, probe, build_root
        )
    (cases_dir / file_manifest["target"]).write_bytes(target_content)
    (cases_dir / file_manifest["dataset"]["source_manifest"]).write_bytes(b"substituted")
    with pytest.raises(ValueError, match="source_manifest SHA-256 mismatch"):
        module.resolve_bound_artifacts(
            file_manifest, cases_dir / "cases.json", artifact_root, probe, build_root
        )
    (cases_dir / file_manifest["dataset"]["source_manifest"]).write_bytes(
        source_manifest_content
    )
    with pytest.raises(ValueError, match="fixture artifact layout"):
        module.resolve_bound_artifacts(
            file_manifest, artifact_root / "smoke" / "cases.json", artifact_root,
            probe, build_root
        )

    safe_output = cases_dir / "results.jsonl"
    module.ensure_output_safe(
        safe_output, cases_dir / "cases.json", identities, probe
    )
    for collision in (
        cases_dir / "cases.json",
        identities["target"],
        identities["source_manifest"],
        next(iter(identities["sources"].values())),
        probe,
    ):
        with pytest.raises(ValueError, match="output collides"):
            module.ensure_output_safe(collision, cases_dir / "cases.json", identities, probe)

    safe_output.write_text("prior-result\n", encoding="utf-8")
    original_replace = module.os.replace
    module.os.replace = lambda *_: (_ for _ in ()).throw(OSError("replace failed"))
    try:
        with pytest.raises(OSError, match="replace failed"):
            module.write_results_atomically(safe_output, [{"case_id": "new"}])
    finally:
        module.os.replace = original_replace
    assert safe_output.read_text(encoding="utf-8") == "prior-result\n"
    assert not list(cases_dir.glob(".results.jsonl.*.tmp"))

    expected_thresholds = module.effective_thresholds(file_manifest)
    exact_result = {
        "transform_direction": "source_to_target",
        "thresholds": expected_thresholds,
        "coarse_converged": True,
        "fine_converged": True,
        "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
    }
    expected_pose = exact_result["transform"]
    assert module.score_case(
        exact_result, expected_pose, expected_thresholds, 0
    )["probe_success"]
    nonzero = module.score_case(exact_result, expected_pose, expected_thresholds, 3)
    assert nonzero["probe_success"] is False
    assert "exit code 3" in nonzero["evaluation_reason"]
    assert not module.score_case(
        exact_result, expected_pose, expected_thresholds, False
    )["probe_success"]
    wrong_direction = {**exact_result, "transform_direction": "target_to_source"}
    assert not module.score_case(
        wrong_direction, expected_pose, expected_thresholds, 0
    )["probe_success"]
    wrong_thresholds = {
        **exact_result,
        "thresholds": {**expected_thresholds, "max_iterations": 41},
    }
    assert not module.score_case(
        wrong_thresholds, expected_pose, expected_thresholds, 0
    )["probe_success"]

    readme = README.read_text(encoding="utf-8")
    assert "auditable assertions" in readme
    assert "real-data gate remains pending" in readme
    assert "do not prove representativeness" in readme
    assert "target_sha256" in readme
    assert "source_manifest_sha256" in readme
    assert "probe SHA-256" in readme
    assert "cases_sha256" in readme
    assert "expected_T_target_source" in readme
    assert "initial_pose" in readme


def test_generator_is_deterministic_and_writes_only_requested_artifact_directory(tmp_path):
    spec = importlib.util.spec_from_file_location("generate_registration_smoke", GENERATOR)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    first = module.generate_clouds()
    second = module.generate_clouds()
    assert first == second
    assert len(first[0]) >= 500
    assert first[2][3] == 1.0
    assert first[2][7] == 0.0
    assert first[2][11] == 0.0
    assert "1664525" in GENERATOR.read_text(encoding="utf-8")


def test_smoke_verifier_requires_exact_truth_and_accuracy_thresholds():
    spec = importlib.util.spec_from_file_location("verify_registration_smoke", SMOKE_VERIFIER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    cosine, sine = 0.8660254037844386, 0.5
    exact = [
        cosine, -sine, 0.0, 1.0,
        sine, cosine, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
    expected = {
        "transform_direction": "source_to_target",
        "T_target_source": exact,
        "translation_m": [1.0, 0.0, 0.0],
        "yaw_deg": 30.0,
    }
    result = {
        "transform_direction": "source_to_target",
        "coarse_converged": True,
        "fine_converged": True,
        "transform": exact,
    }
    summary = module.verify(expected, result)
    assert summary["translation_error_m"] < 0.05
    assert summary["yaw_error_deg"] < 1.0

    bad_expected = {**expected, "translation_m": [1.0, 0.1, 0.0]}
    with pytest.raises(ValueError, match="exact smoke transform"):
        module.verify(bad_expected, result)

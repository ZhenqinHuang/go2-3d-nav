import re
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "manifests/go2_3d_nav_foxy.repos"
LOCK = ROOT / "manifests/go2_3d_nav_versions.lock"
LICENSE_NOTES = ROOT / "docs/third_party/go2-3d-navigation.md"

EXPECTED_REPOSITORIES = {
    "src/vendor/kiss_matcher": "https://github.com/MIT-SPARK/KISS-Matcher.git",
    "src/vendor/small_gicp": "https://github.com/koide3/small_gicp.git",
    "src/vendor/scan_planner": "https://github.com/xiaoqi371317/SCAN-Planner-Ros2.git",
    "third_party/pct_planner": "https://github.com/byangw/PCT_planner.git",
}


def test_all_selected_dependencies_are_pinned_to_full_commits():
    data = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
    repositories = data["repositories"]

    assert set(repositories) == set(EXPECTED_REPOSITORIES)
    for path, expected_url in EXPECTED_REPOSITORIES.items():
        repository = repositories[path]
        assert repository["type"] == "git"
        assert repository["url"] == expected_url
        assert re.fullmatch(r"[0-9a-f]{40}", repository["version"])


def test_version_lock_matches_manifest_and_records_compatibility_risks():
    manifest = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))["repositories"]
    lock = yaml.safe_load(LOCK.read_text(encoding="utf-8"))

    assert lock["ros_distro"] == "foxy"
    assert lock["platform"] == "aarch64"
    assert lock["dependencies"] == {
        path: repository["version"] for path, repository in manifest.items()
    }
    assert lock["pct"]["jetson_cuda"] == "11.4.19"
    assert lock["pct"]["upstream_minimum_cuda"] == "11.7"
    assert lock["scan_planner"]["foxy_patch_required"] is True


def test_license_notes_record_distribution_boundaries():
    text = LICENSE_NOTES.read_text(encoding="utf-8")

    assert "KISS-Matcher" in text and "MIT" in text
    assert "small_gicp" in text and "MIT" in text
    assert "SCAN-Planner" in text and "Apache-2.0" in text
    assert "PCT Planner" in text and "GPLv2" in text
    assert "commercial" in text.lower()

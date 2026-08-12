import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
LOCK = ROOT / "config" / "lidar_camera_calibration_versions.json"
SCRIPT = ROOT / "scripts" / "3d_nav" / "lidar_camera_calibration_container.ps1"


def test_container_version_lock_and_wrapper_are_reproducible_and_read_only():
    lock = json.loads(LOCK.read_text(encoding="utf-8"))

    assert lock == {
        "schema_version": 1,
        "image": "go2/direct-visual-lidar-calibration:humble-superglue-02a0dc0",
        "image_id": "sha256:a8ee11be5a35eac0624da0d9c2c48543ac54b89d0ee917d578505507b9deab93",
        "architecture": "amd64",
        "calibration_repository": "https://github.com/koide3/direct_visual_lidar_calibration.git",
        "calibration_commit": "02a0dc039f5509708f384be4ff3228e0ae09352d",
        "dockerfile": "docker/humble/Dockerfile_with_superglue",
        "dockerfile_sha256": "b11725dd8305a64f6ccf50949d9c5f4afa5ccdef61a061027ba54b153318d5d3",
        "base_image_digest": "sha256:999562d8683cce93aa583fc511f3add300cb8f0bb8dc5985bf882ff7f53eed4a",
        "superglue_repository": "https://github.com/magicleap/SuperGluePretrainedNetwork.git",
        "superglue_commit": "ddcf11f42e7e0732a0c4607648f9448ea8d73590",
    }

    script = SCRIPT.read_text(encoding="utf-8")
    assert "ValidateSet('Build', 'Verify')" in script
    assert "docker image inspect" in script
    assert "Invoke-Docker build" in script
    assert "ros2 pkg executables direct_visual_lidar_calibration" in script
    assert "from models.matching import Matching" in script
    assert "rt/lowcmd" not in script
    assert "/lowcmd" not in script


def test_wrapper_compares_docker_output_as_trimmed_lines():
    script = SCRIPT.read_text(encoding="utf-8")
    assert 'ForEach-Object { $_.Trim() }' in script
    assert '-notcontains "direct_visual_lidar_calibration $name"' in script


def test_superglue_import_probe_needs_no_nested_quotes():
    script = SCRIPT.read_text(encoding="utf-8")
    assert "python3 -c 'import cv2,torch;from models.matching import Matching'" in script

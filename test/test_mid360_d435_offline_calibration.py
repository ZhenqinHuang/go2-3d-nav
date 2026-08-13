from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import pytest


SCRIPT = Path(__file__).parents[1] / "scripts" / "3d_nav" / "mid360_d435_offline_calibration.py"
EXTRINSICS = Path(__file__).parents[1] / "src" / "Go2_bringup" / "run_mid360_d435_extrinsics.sh"


def load_module():
    spec = spec_from_file_location("mid360_d435_offline_calibration", SCRIPT)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_manifest_rejects_missing_or_unpaired_runs():
    validate_capture_manifest = load_module().validate_capture_manifest

    with pytest.raises(ValueError, match="at least one paired run is required"):
        validate_capture_manifest({"runs": []})

    with pytest.raises(ValueError, match="paired Livox and D435 bags"):
        validate_capture_manifest({"runs": [{"id": "position-01"}]})


def test_export_requires_livox_image_and_camera_info_topics(tmp_path):
    export_pair = load_module().export_pair

    with pytest.raises(ValueError, match="missing required topic"):
        export_pair(tmp_path / "livox", tmp_path / "d435", tmp_path / "out")


def test_export_writes_rosbag2_version_9():
    source = SCRIPT.read_text(encoding="utf-8")

    assert "Writer(output_bag, version=9)" in source


def test_extrinsics_launcher_publishes_only_the_selected_static_transform():
    source = EXTRINSICS.read_text(encoding="utf-8")

    assert "livox_frame" in source
    assert "camera_color_optical_frame" in source
    assert "0.045700790148901674" in source
    assert "0.03613705675018517" in source
    assert "-0.011662466838044712" in source
    assert "-0.44575884877479766" in source
    assert "0.46208056813306425" in source
    assert "-0.5419046766283893" in source
    assert "0.5423282389301451" in source
    assert source.count("static_transform_publisher") == 1

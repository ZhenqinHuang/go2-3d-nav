import importlib.util
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OBSERVER = ROOT / "src/Go2_localization/odom_tf_bridge/odom_tf_bridge/unitree_pose_motion_observer.py"


def load():
    spec = importlib.util.spec_from_file_location("manual_observer", OBSERVER)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_interrupt_persists_samples_atomically(tmp_path):
    module = load()
    output = tmp_path / "motion.json"
    calls = []

    def capture():
        calls.append("capture")
        raise KeyboardInterrupt

    assert module.capture_with_atomic_result(capture, lambda interrupted: {
        "interrupted": interrupted, "samples": [1],
    }, output) == 130
    assert json.loads(output.read_text(encoding="utf-8")) == {
        "interrupted": True, "samples": [1],
    }
    assert not list(tmp_path.glob(".motion.json.*.tmp"))


def test_graceful_rclpy_shutdown_persists_samples_as_interrupted(tmp_path):
    module = load()
    output = tmp_path / "motion.json"

    assert module.capture_with_atomic_result(lambda: True, lambda interrupted: {
        "interrupted": interrupted, "samples": [1],
    }, output) == 130
    assert json.loads(output.read_text(encoding="utf-8")) == {
        "interrupted": True, "samples": [1],
    }

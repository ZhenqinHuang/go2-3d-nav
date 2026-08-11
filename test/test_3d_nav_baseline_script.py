from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/3d_nav/capture_foxy_baseline.sh"
GIT_ATTRIBUTES = ROOT / ".gitattributes"


def test_baseline_capture_is_read_only_and_collects_required_evidence():
    text = SCRIPT.read_text(encoding="utf-8")

    required_commands = (
        "set -euo pipefail",
        "ros2 doctor --report",
        "ros2 topic list -t",
        "ros2 pkg list",
        "tegrastats",
        "git status --short",
        "ip -br addr",
        "ip route get 192.168.123.18",
        "ip route get 192.168.123.161",
        "ip route get 192.168.1.158",
        "ip route get 1.1.1.1",
        "15000|15001",
        "go2-motion-sender.service",
    )
    for command in required_commands:
        assert command in text

    forbidden_commands = (
        "apt upgrade",
        "apt-get upgrade",
        "rm -rf",
        "systemctl restart",
        "systemctl stop",
        "systemctl start",
        "ros2 topic pub",
        "ros2 action send_goal",
    )
    for command in forbidden_commands:
        assert command not in text


def test_baseline_capture_only_writes_under_artifacts():
    text = SCRIPT.read_text(encoding="utf-8")

    assert 'OUTPUT_ROOT="${WORKSPACE_ROOT}/artifacts/3d_nav_feasibility/baseline"' in text
    assert "mktemp" not in text
    assert "/home/nvidia/Go2_Nav_ws/build" not in text
    assert "/home/nvidia/Go2_Nav_ws/install" not in text
    assert "/home/nvidia/Go2_Nav_ws/log" not in text
    assert '! -name "empty_files.txt"' in text


def test_shell_scripts_are_exported_with_linux_line_endings():
    rules = GIT_ATTRIBUTES.read_text(encoding="utf-8").splitlines()

    assert "*.sh text eol=lf" in rules
    assert "*.patch text eol=lf" in rules

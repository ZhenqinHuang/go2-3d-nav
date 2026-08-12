from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CAPTURE = ROOT / "scripts/3d_nav/capture_stationary_full_sensors.sh"
NODE_GATE = ROOT / "scripts/3d_nav/capture_node_gate.py"


def test_manual_mode_is_explicit_and_keeps_robot_control_out_of_the_collector():
    text = CAPTURE.read_text(encoding="utf-8")
    assert "--manual-handeye" in text
    assert "--unitree-bridge FILE" in text
    assert "--unitree-observer FILE" in text
    assert "--unitree-cyclonedds-setup FILE" in text
    assert "publish_tf:=false" in text
    assert 'if test "${MANUAL_HANDEYE}" = true; then' in text
    assert "manual-remote-only-no-programmatic-control" in text


def test_manual_mode_records_the_candidate_pose_and_does_not_apply_stationary_limits():
    text = CAPTURE.read_text(encoding="utf-8")
    manual = text[text.index('if test "${MANUAL_HANDEYE}" = true; then', text.index('begin_phase prelaunch-safety')):]
    assert "/unitree/odom" in manual
    assert 'start_ros_process "unitree_bridge" unitree /usr/bin/python3 "${UNITREE_BRIDGE}"' in manual
    assert 'start_ros_process "manual_observer"' in manual
    assert "manual-handeye-ready.json" in manual
    assert "operator_start_file" in manual
    assert "manual-operator-start-timeout" in manual
    assert 'run_rate_probe /Odometry fast-odometry' in manual
    fast_gate = text[text.index('if test "${MANUAL_HANDEYE}" = true; then\n  run_rate_probe /Odometry'):]
    assert "--max-linear-speed" not in fast_gate.split("elif !", 1)[0]


def test_manual_mode_requires_live_unitree_odom_before_the_operator_can_start():
    text = CAPTURE.read_text(encoding="utf-8")
    gate = 'run_rate_probe /unitree/odom unitree-odom nav_msgs/msg/Odometry unitree_odom 5 --reliability reliable --topic-ready-timeout 10'
    assert gate in text
    assert text.index(gate) < text.index('start_ros_process "bag"')


def test_manual_bridge_uses_the_robot_cyclonedds_environment_only():
    text = CAPTURE.read_text(encoding="utf-8")
    assert 'unitree) printf' in text
    assert 'source "${UNITREE_CYCLONEDDS_SETUP}"' in text
    assert 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' in text
    assert "--unitree-interface IFACE" in text
    assert "--unitree-peer IPV4" in text
    assert "--unitree-interface) UNITREE_INTERFACE=" in text
    assert "--unitree-peer) UNITREE_PEER=" in text
    assert "UNITREE_INTERFACE= UNITREE_PEER=" in text
    assert 'ipaddress.ip_address(sys.argv[1])' in text
    assert 'name=\\"${UNITREE_INTERFACE}\\"' in text
    assert 'Address=\\"${UNITREE_PEER}\\"' in text
    assert 'start_ros_process "unitree_bridge" unitree' in text
    assert 'start_ros_process "manual_observer" all' in text


def test_manual_mode_uses_its_own_graph_convergence_process_set():
    text = CAPTURE.read_text(encoding="utf-8")
    convergence = text[text.index("wait_for_node_graph_convergence()"):
                       text.index("run_silence_probe()")]
    assert 'if test "${MANUAL_HANDEYE}" = true; then' in convergence
    assert '"unitree_bridge=${RUN_TMP}/evidence/process-unitree_bridge.txt"' in convergence
    assert '"manual_observer=${RUN_TMP}/evidence/process-manual_observer.txt"' in convergence
    assert '"stationary_monitor=${RUN_TMP}/evidence/process-stationary_monitor.txt"' not in convergence.split(
        'else', 1)[0]


def test_node_graph_gate_accepts_only_the_two_manual_helper_roles():
    text = NODE_GATE.read_text(encoding="utf-8")
    assert '"unitree_bridge": "/unitree_pose_bridge_node"' in text
    assert '"manual_observer": "/unitree_pose_manual_observer"' in text


def test_manual_mode_control_safety_helpers_cover_the_operator_wait_period():
    text = CAPTURE.read_text(encoding="utf-8")
    watchdog = text[text.index("start_control_watchdog()"):
                    text.index("start_tf_owner_watchdog()")]
    assert 'watchdog_duration=$((CAPTURE_DURATION + 900))' in watchdog
    assert '"operator_timeout_seconds": 600' in text
    assert 'for MANUAL_WAIT_SECOND in $(seq 1 600)' in text
    assert '--duration "$((CAPTURE_DURATION + 900))"' in text

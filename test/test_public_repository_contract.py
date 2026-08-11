import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FORBIDDEN_ENDPOINTS = {"121" + ".40.212.85", "jqg" + ".yihexiaozhong.com"}
FORBIDDEN_DEVICE_IDS = {"317622" + "070925", "254843" + "064768"}
SECRET_QUERY = re.compile(
    r"(?:[?&]|^)(?:token|api_key|secret)=([A-Za-z0-9_-]{16,})",
    re.IGNORECASE,
)


def public_text_files():
    for path in ROOT.rglob("*"):
        if not path.is_file():
            continue
        relative = path.relative_to(ROOT)
        if any(part in {".git", ".pytest_cache", "vendor"} for part in relative.parts):
            continue
        content = path.read_bytes()
        if b"\0" in content:
            continue
        try:
            content.decode("utf-8")
        except UnicodeDecodeError:
            continue
        yield path


def test_public_tree_contains_no_live_endpoint_or_query_secret():
    findings = []
    for path in public_text_files():
        text = path.read_text(encoding="utf-8", errors="replace")
        if (
            any(endpoint in text for endpoint in FORBIDDEN_ENDPOINTS)
            or any(device_id in text for device_id in FORBIDDEN_DEVICE_IDS)
            or SECRET_QUERY.search(text)
        ):
            findings.append(str(path.relative_to(ROOT)))
    assert findings == []


def test_public_archive_excludes_private_data_and_checkouts():
    attributes = (ROOT / ".gitattributes").read_text(encoding="utf-8")
    required = {
        "* text=auto eol=lf",
        "/.codex_backups export-ignore",
        "/src/vendor export-ignore",
        "/third_party export-ignore",
        "maps/*.pcd export-ignore",
        "maps/*.pgm export-ignore",
        "maps/*.yaml export-ignore",
        "MID360_map.pgm export-ignore",
        "src/Go2_localization/PCD/*.pcd export-ignore",
        "src/Go2_localization/fast_lio_localization_ros2/PCD/*.pcd export-ignore",
        "交付文档.md export-ignore",
        "/.codex export-ignore",
        "frames.gv export-ignore",
        "frames.pdf export-ignore",
    }
    assert required.issubset(set(attributes.splitlines()))


def test_local_ignores_cover_generated_and_sensitive_data():
    ignored = set((ROOT / ".gitignore").read_text(encoding="utf-8").splitlines())
    required = {
        ".codex_backups/",
        "src/vendor/",
        "third_party/",
        "artifacts/",
        "*.db3",
        "*.mcap",
        "*.bundle/",
        ".env",
        ".env.*",
        "*.pem",
        "*.key",
        "MID360_map.pgm",
        "maps/*.pcd",
        "maps/*.pgm",
        "maps/*.yaml",
        "src/Go2_localization/PCD/*.pcd",
        "src/Go2_localization/fast_lio_localization_ros2/PCD/*.pcd",
    }
    assert required.issubset(ignored)


def test_web_bridge_requires_private_runtime_configuration():
    runner = (ROOT / "src/Go2_bringup/run_web_bridge.sh").read_text(encoding="utf-8")
    launch = (ROOT / "src/Go2_web_bridge/launch/web_bridge.launch.py").read_text(
        encoding="utf-8"
    )
    node = (ROOT / "src/Go2_web_bridge/Go2_web_bridge/web_bridge_node.py").read_text(
        encoding="utf-8"
    )
    assert 'SERVER_URL="${SERVER_URL:-}"' in runner
    assert "SERVER_URL is required" in runner
    assert 'log "SERVER_URL=${SERVER_URL}"' not in runner
    assert "DeclareLaunchArgument(\n        'server_url',\n        description=" in launch
    assert "self.declare_parameter('server_url', '')" in node
    assert "server_url is required" in node
    assert "断开: {e}" not in node

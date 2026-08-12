#!/usr/bin/env python3
"""Create and verify the offline feasibility source/build evidence chain."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import posixpath
import re
import shutil
import stat
import subprocess
import tarfile
import tempfile


PINNED_DEPENDENCIES = {
    "kiss_matcher": "669fe866b1c612daa3702292571c25dc1bc61c86",
    "small_gicp": "8a2d3734f699c042db74ae61d295b0b928163526",
    "scan_planner": "103bce48bd9de783511d20e286c5e6299b79e47a",
}
CRITICAL_FILES = (
    "scripts/3d_nav/run_shadow_benchmark.sh",
    "scripts/3d_nav/summarize_shadow_benchmark.py",
    "scripts/3d_nav/validate_feasibility_bag.py",
    "scripts/3d_nav/publish_test_initial_path.py",
    "scripts/3d_nav/build_foxy_feasibility.sh",
    "scripts/3d_nav/export_feasibility_source.sh",
    "scripts/3d_nav/feasibility_provenance.py",
    "config/3d_nav/feasibility_topics.yaml",
    "manifests/go2_3d_nav_versions.lock",
    "src/Go2_navigation/go2_3d_nav_bringup/launch/scan_shadow.launch.py",
    "src/Go2_navigation/go2_3d_nav_bringup/config/scan_shadow.yaml",
    "compat/foxy/scan_planner/0001-foxy-api.patch",
    "compat/foxy/scan_planner/0002-foxy-plan-env-callbacks.patch",
    "compat/foxy/scan_planner/0003-export-pcl-dependency.patch",
    "compat/foxy/scan_planner/0004-production-freeze-gate.patch",
    "scripts/3d_nav/build_fastlio_capture_staging.sh",
    "compat/foxy/fast_lio/0001-foxy-trigger-request.patch",
    "compat/foxy/fast_lio/0002-capture-no-write.patch",
    "compat/foxy/livox_ros_driver2/0001-mid360s-network.patch",
    "scripts/3d_nav/build_rosbag2_capture_staging.sh",
    "compat/foxy/rosbag2/0001-wait-for-publisher-qos.patch",
    "src/Go2_navigation/go2_3d_nav_bringup/launch/scan_navigation.launch.py",
    "src/Go2_navigation/go2_3d_nav_bringup/config/scan_navigation.yaml",
)
ARTIFACT_KEYS = {
    "runner_sha256": CRITICAL_FILES[0],
    "summarizer_sha256": CRITICAL_FILES[1],
    "bag_validator_sha256": CRITICAL_FILES[2],
    "publisher_sha256": CRITICAL_FILES[3],
    "bag_contract_sha256": CRITICAL_FILES[7],
    "versions_lock_sha256": CRITICAL_FILES[8],
    "launch_source_sha256": CRITICAL_FILES[9],
    "planner_config_sha256": CRITICAL_FILES[10],
}
HEX40 = re.compile(r"[0-9a-f]{40}\Z")
HEX64 = re.compile(r"[0-9a-f]{64}\Z")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def regular(path, label):
    path = Path(path)
    if (
        path.is_symlink() or not path.is_file()
        or path.absolute() != path.resolve()
    ):
        raise ValueError(f"{label} must be a regular non-symlink file")
    return path.resolve()


def directory(path, label):
    path = Path(path)
    if path.is_symlink() or not path.is_dir() or path.absolute() != path.resolve():
        raise ValueError(f"{label} must be a canonical non-symlink directory")
    return path.resolve()


def relative_regular(root, relative):
    path = root / relative
    resolved = regular(path, relative)
    if resolved.parent != root and root not in resolved.parents:
        raise ValueError(f"critical file escaped source root: {relative}")
    return resolved


def parse_dependencies(values):
    dependencies = {}
    for value in values:
        if value.count("=") != 1:
            raise ValueError("dependency must be name=commit")
        name, commit = value.split("=", 1)
        if name in dependencies or not HEX40.fullmatch(commit):
            raise ValueError("duplicate dependency or invalid commit")
        dependencies[name] = commit
    if dependencies != PINNED_DEPENDENCIES:
        raise ValueError("dependencies do not match the pinned feasibility set")
    return dependencies


def write_new_json(path, value):
    path = Path(path)
    if path.exists() or path.is_symlink():
        raise ValueError("output must be new")
    parent = directory(path.parent, "output parent")
    data = (json.dumps(value, sort_keys=True) + "\n").encode()
    descriptor, temporary_name = tempfile.mkstemp(prefix=f".{path.name}.", dir=parent)
    temporary = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.chmod(temporary, 0o600)
        os.link(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def critical_snapshot(root):
    return {
        relative: {
            "size": relative_regular(root, relative).stat().st_size,
            "sha256": sha(relative_regular(root, relative)),
        }
        for relative in CRITICAL_FILES
    }


def canonical_digest(value):
    return hashlib.sha256(json.dumps(
        value, sort_keys=True, separators=(",", ":")
    ).encode()).hexdigest()


def archive_closure_stream(stream, prefix):
    if not isinstance(prefix, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", prefix):
        raise ValueError("archive prefix must be one safe directory name")
    result = []
    members = stream.getmembers()
    names = [member.name.rstrip("/") for member in members]
    if len(names) != len(set(names)):
        raise ValueError("archive contains duplicate members")
    symlinks = {member.name.rstrip("/") for member in members if member.issym()}
    if any(
        name.startswith(f"{link}/")
        for name in names for link in symlinks if name != link
    ):
        raise ValueError("archive member traverses an archive symlink")
    for member in members:
        name = member.name.rstrip("/")
        if name == prefix and member.isdir():
            continue
        if not name.startswith(f"{prefix}/"):
            raise ValueError("archive member escaped the declared prefix")
        relative = name[len(prefix) + 1:]
        parts = Path(relative).parts
        if not relative or Path(relative).is_absolute() or ".." in parts:
            raise ValueError("archive member path is unsafe")
        if member.isdir():
            continue
        if member.isfile():
            extracted = stream.extractfile(member)
            if extracted is None:
                raise ValueError(f"archive member cannot be read: {relative}")
            content = extracted.read()
            result.append({
                "path": relative, "type": "regular", "size": len(content),
                "sha256": hashlib.sha256(content).hexdigest(),
            })
        elif member.issym():
            target = member.linkname
            resolved = posixpath.normpath(posixpath.join(
                posixpath.dirname(relative), target
            ))
            if target.startswith("/") or resolved == ".." or resolved.startswith("../"):
                raise ValueError(f"archive symlink escaped source tree: {relative}")
            content = target.encode()
            result.append({
                "path": relative, "type": "symlink", "size": len(content),
                "sha256": hashlib.sha256(content).hexdigest(),
            })
        else:
            raise ValueError(f"unsupported archive member type: {relative}")
    return sorted(result, key=lambda item: item["path"])


def archive_closure(archive, prefix):
    with tarfile.open(archive, "r:*") as stream:
        return archive_closure_stream(stream, prefix)


def source_closure(root):
    result = []
    for current, directories, files in os.walk(root, followlinks=False):
        current_path = Path(current)
        relative_directory = current_path.relative_to(root)
        if relative_directory == Path("."):
            directories[:] = [name for name in directories if name not in {".git", "artifacts"}]
        else:
            directories[:] = [name for name in directories if name != ".git"]
        names = list(files)
        names.extend(name for name in directories if (current_path / name).is_symlink())
        directories[:] = [name for name in directories if not (current_path / name).is_symlink()]
        for name in names:
            path = current_path / name
            relative = path.relative_to(root).as_posix()
            if name == ".git":
                continue
            if path.is_symlink():
                target = os.readlink(path)
                resolved = path.parent.joinpath(target).resolve()
                if root != resolved and root not in resolved.parents:
                    raise ValueError(f"source symlink escaped tree: {relative}")
                content = target.encode()
                kind = "symlink"
            elif path.is_file():
                content = path.read_bytes()
                kind = "regular"
            else:
                raise ValueError(f"unsupported source tree entry: {relative}")
            result.append({
                "path": relative, "type": kind, "size": len(content),
                "sha256": hashlib.sha256(content).hexdigest(),
            })
    return sorted(result, key=lambda item: item["path"])


def critical_from_members(members):
    by_path = {item["path"]: item for item in members}
    result = {}
    for relative in CRITICAL_FILES:
        item = by_path.get(relative)
        if item is None or item["type"] != "regular":
            raise ValueError(f"archive does not contain regular critical file: {relative}")
        result[relative] = {"size": item["size"], "sha256": item["sha256"]}
    return result


def load_sidecar_value(source_provenance):
    sidecar = regular(source_provenance, "source provenance")
    value = json.loads(sidecar.read_text(encoding="utf-8"))
    archive_value = value.get("source_archive")
    files = value.get("files")
    members = value.get("archive_members")
    if (
        value.get("schema_version") != 2
        or not HEX40.fullmatch(str(value.get("workspace_commit", "")))
        or value.get("dependencies") != PINNED_DEPENDENCIES
        or not isinstance(files, dict)
        or set(files) != set(CRITICAL_FILES)
        or not isinstance(archive_value, dict)
        or set(archive_value) != {"path", "size", "sha256"}
        or not isinstance(archive_value.get("path"), str)
        or type(archive_value.get("size")) is not int
        or archive_value["size"] < 0
        or not HEX64.fullmatch(str(archive_value.get("sha256", "")))
        or not isinstance(members, list) or not members
        or not HEX64.fullmatch(str(value.get("archive_tree_sha256", "")))
        or canonical_digest(members) != value["archive_tree_sha256"]
    ):
        raise ValueError("invalid source provenance schema")
    return sidecar, value


def file_identity(status):
    return (
        status.st_dev, status.st_ino, status.st_mode, status.st_size,
        status.st_mtime_ns,
    )


@contextmanager
def verified_archive(value):
    archive_value = value["source_archive"]
    archive = Path(archive_value["path"])
    if (
        not archive.is_absolute() or archive.parent.is_symlink()
        or archive.parent.absolute() != archive.parent.resolve()
    ):
        raise ValueError("source archive path must be canonical")
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(archive, flags)
    with os.fdopen(descriptor, "rb") as raw:
        before = os.fstat(raw.fileno())
        path_before = os.stat(archive, follow_symlinks=False)
        if not stat.S_ISREG(before.st_mode) or file_identity(before) != file_identity(path_before):
            raise ValueError("source archive must be one stable regular file")
        digest = hashlib.sha256()
        while True:
            chunk = raw.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
        if before.st_size != archive_value["size"] or digest.hexdigest() != archive_value["sha256"]:
            raise ValueError("source archive identity differs from provenance")
        raw.seek(0)
        with tarfile.open(fileobj=raw, mode="r:*") as stream:
            observed_members = archive_closure_stream(stream, value.get("archive_prefix"))
            if (
                value["archive_members"] != observed_members
                or value["files"] != critical_from_members(observed_members)
            ):
                raise ValueError("source archive closure differs from provenance")
            yield archive, stream, observed_members
        after = os.fstat(raw.fileno())
        try:
            path_after = os.stat(archive, follow_symlinks=False)
        except FileNotFoundError as error:
            raise ValueError("source archive path changed during verification") from error
        if file_identity(after) != file_identity(before) or file_identity(path_after) != file_identity(before):
            raise ValueError("source archive changed during verification")


def load_sidecar_archive(source_provenance):
    sidecar, value = load_sidecar_value(source_provenance)
    with verified_archive(value) as (archive, _, observed_members):
        return sidecar, value, archive, observed_members


def load_source(source_root, source_provenance):
    root = directory(source_root, "source root")
    sidecar, value, _, members = load_sidecar_archive(source_provenance)
    if source_closure(root) != members:
        raise ValueError("extracted source tree differs from archive closure")
    workspace_mode = "archive"
    git_probe = subprocess.run(
        ["git", "-C", str(root), "rev-parse", "--is-inside-work-tree"],
        capture_output=True, text=True, check=False,
    )
    if git_probe.returncode == 0:
        commit = subprocess.check_output(
            ["git", "-C", str(root), "rev-parse", "HEAD"], text=True
        ).strip()
        dirty = subprocess.check_output(
            [
                "git", "-C", str(root), "status", "--porcelain",
                "--untracked-files=all", "--", ".", ":(exclude)src/vendor/**",
            ],
            text=True,
        )
        if commit != value["workspace_commit"] or dirty:
            raise ValueError("Git source must be clean and match source provenance")
        workspace_mode = "git-clean"
    return root, sidecar, value, workspace_mode


def under(path, root):
    return path == root or root in path.parents


def install_closure(install, patched_source, build_root, foxy_prefix):
    result = []
    roles = (
        ("install", install), ("patched_source", patched_source),
        ("build", build_root), ("foxy", foxy_prefix),
    )

    def role_for(resolved):
        return next((name for name, root in roles if under(resolved, root)), None)

    def through_symlink(logical):
        current = logical
        while current != install:
            if current.is_symlink():
                return True
            current = current.parent
        return False

    def visit(logical_directory, ancestors):
        try:
            resolved_directory = logical_directory.resolve(strict=True)
        except OSError as error:
            raise ValueError(f"dangling install directory: {logical_directory}") from error
        if not resolved_directory.is_dir() or role_for(resolved_directory) is None:
            raise ValueError(f"install directory escaped allowed roles: {logical_directory}")
        identity = (resolved_directory.stat().st_dev, resolved_directory.stat().st_ino)
        if identity in ancestors:
            raise ValueError(f"install directory symlink cycle: {logical_directory}")
        next_ancestors = {*ancestors, identity}
        for child in sorted(logical_directory.iterdir(), key=lambda path: path.name):
            if child.is_dir():
                visit(child, next_ancestors)
            elif child.is_file() or child.is_symlink():
                record(child)
            else:
                raise ValueError(f"unsupported install entry: {child}")

    def record(logical):
        try:
            resolved = logical.resolve(strict=True)
        except OSError as error:
            raise ValueError(f"dangling install entry: {logical}") from error
        if not resolved.is_file():
            raise ValueError(f"install entry does not resolve to a file: {logical}")
        role = role_for(resolved)
        if role is None:
            raise ValueError(f"install entry escaped allowed roles: {logical} -> {resolved}")
        result.append({
            "logical_path": logical.relative_to(install).as_posix(),
            "resolved_path": str(resolved),
            "role": role,
            "type": "symlink" if through_symlink(logical) else "regular",
            "size": resolved.stat().st_size,
            "sha256": sha(resolved),
        })

    visit(install, set())
    return result


def install_artifacts(root, patched_source, build_root, install, foxy_prefix):
    closure = install_closure(install, patched_source, build_root, foxy_prefix)
    by_path = {item["logical_path"]: item for item in closure}
    launch_name = "go2_3d_nav_bringup/share/go2_3d_nav_bringup/launch/scan_shadow.launch.py"
    config_name = "go2_3d_nav_bringup/share/go2_3d_nav_bringup/config/scan_shadow.yaml"
    launch_install = by_path.get(launch_name)
    config_install = by_path.get(config_name)
    if launch_install is None or config_install is None:
        raise ValueError("installed launch/config identity is missing")
    artifacts = {key: sha(relative_regular(root, relative)) for key, relative in ARTIFACT_KEYS.items()}
    artifacts["launch_source_sha256"] = sha(relative_regular(
        patched_source, ARTIFACT_KEYS["launch_source_sha256"]
    ))
    artifacts["planner_config_sha256"] = sha(relative_regular(
        patched_source, ARTIFACT_KEYS["planner_config_sha256"]
    ))
    artifacts.update({
        "launch_install_sha256": launch_install["sha256"],
        "planner_config_install_sha256": config_install["sha256"],
        "scan_install_tree_sha256": canonical_digest(closure),
    })
    if artifacts["launch_source_sha256"] != artifacts["launch_install_sha256"]:
        raise ValueError("installed launch differs from source")
    if artifacts["planner_config_sha256"] != artifacts["planner_config_install_sha256"]:
        raise ValueError("installed config differs from source")
    return artifacts, closure


def patched_snapshot(root):
    members = source_closure(root)
    return {
        "root": str(root), "members": members,
        "tree_sha256": canonical_digest(members),
    }


def load_patched_snapshot(path, root):
    evidence = regular(path, "patched source snapshot")
    value = json.loads(evidence.read_text(encoding="utf-8"))
    observed = patched_snapshot(root)
    if value != observed:
        raise ValueError("patched source changed after its pre-build snapshot")
    return evidence, value


def command_source(args):
    root = directory(args.source_root, "source root")
    archive = regular(args.archive, "source archive")
    if not HEX40.fullmatch(args.workspace_commit):
        raise ValueError("workspace commit must be a lowercase 40-hex identity")
    dependencies = parse_dependencies(args.dependency)
    members = archive_closure(archive, args.archive_prefix)
    files = critical_from_members(members)
    if files != critical_snapshot(root):
        raise ValueError("archive critical files differ from source identities")
    recorded_archive = archive
    if args.recorded_archive:
        recorded_archive = Path(args.recorded_archive)
        if (
            not recorded_archive.is_absolute()
            or recorded_archive.parent.absolute() != recorded_archive.parent.resolve()
            or recorded_archive.parent.is_symlink()
        ):
            raise ValueError("recorded archive path must be canonical")
    value = {
        "schema_version": 2,
        "workspace_commit": args.workspace_commit,
        "archive_prefix": args.archive_prefix,
        "source_archive": {
            "path": str(recorded_archive), "size": archive.stat().st_size,
            "sha256": sha(archive),
        },
        "dependencies": dependencies,
        "files": files,
        "archive_members": members,
        "archive_tree_sha256": canonical_digest(members),
    }
    write_new_json(args.output, value)


def extract_verified_stream(stream, destination, prefix):
    root = destination / prefix
    root.mkdir(mode=0o700)
    entries = []
    for member in stream.getmembers():
        name = member.name.rstrip("/")
        if name == prefix:
            continue
        relative = name[len(prefix) + 1:]
        path = root.joinpath(*relative.split("/"))
        if root not in path.parents:
            raise ValueError("archive extraction path escaped root")
        entries.append((member, path))
    for member, path in entries:
        if member.isdir():
            path.mkdir(mode=0o700, parents=True, exist_ok=True)
    for member, path in entries:
        if not member.isfile():
            continue
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_NOFOLLOW", 0)
        descriptor = os.open(path, flags, 0o700 if member.mode & 0o111 else 0o600)
        extracted = stream.extractfile(member)
        if extracted is None:
            os.close(descriptor)
            raise ValueError(f"archive member cannot be extracted: {member.name}")
        with os.fdopen(descriptor, "wb") as output:
            shutil.copyfileobj(extracted, output)
            output.flush()
            os.fsync(output.fileno())
    for member, path in entries:
        if not member.issym():
            continue
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        os.symlink(member.linkname, path)
    return root


def command_extract(args):
    _, value = load_sidecar_value(args.source_provenance)
    parent = directory(args.output_parent, "extraction parent")
    temporary = Path(tempfile.mkdtemp(prefix=".source.", dir=parent))
    os.chmod(temporary, 0o700)
    try:
        with verified_archive(value) as (_, stream, members):
            extracted = extract_verified_stream(stream, temporary, value["archive_prefix"])
        root = directory(extracted, "extracted source root")
        if source_closure(root) != members:
            raise ValueError("private extracted source differs from archive closure")
        print(root)
    except Exception:
        shutil.rmtree(temporary)
        raise


def command_snapshot_patched(args):
    root = directory(args.patched_source_root, "patched source root")
    write_new_json(args.output, patched_snapshot(root))


def validate_build_roots(source_root, patched_source, build_root, install, foxy_prefix):
    expected_parent = source_root / "artifacts/3d_nav_feasibility/build"
    source_parent = build_root / "source"
    if build_root.parent != expected_parent:
        raise ValueError("build root is outside the staging build parent")
    if install.parent != build_root or install.name != "install":
        raise ValueError("install root is not the build root install directory")
    if (
        patched_source.parent.parent != source_parent
        or not patched_source.parent.name.startswith(".source.")
    ):
        raise ValueError("patched source is not the private extracted build source")
    if under(foxy_prefix, build_root) or under(build_root, foxy_prefix):
        raise ValueError("Foxy and build roots must be distinct")


def command_build(args):
    root, sidecar, source, _ = load_source(args.source_root, args.source_provenance)
    patched_source = directory(args.patched_source_root, "patched source root")
    build_root = directory(args.build_root, "build root")
    install = directory(args.install_prefix, "install prefix")
    foxy_prefix = directory(args.foxy_prefix, "Foxy prefix")
    validate_build_roots(root, patched_source, build_root, install, foxy_prefix)
    snapshot_file, snapshot = load_patched_snapshot(args.patched_source_before, patched_source)
    if snapshot_file.parent != build_root:
        raise ValueError("patched source snapshot must be inside the build root")
    environment = regular(args.build_environment, "build environment")
    command_file = regular(args.build_command_file, "build command")
    output = Path(args.output).absolute()
    if (
        environment != build_root / "build-environment.txt"
        or command_file != build_root / "build-command.txt"
        or output != build_root / "build_manifest.json"
    ):
        raise ValueError("build evidence must be inside the build root")
    if not command_file.read_text(encoding="utf-8").strip():
        raise ValueError("build command is empty")
    artifacts, closure = install_artifacts(
        root, patched_source, build_root, install, foxy_prefix
    )
    value = {
        "schema_version": 2,
        "source_provenance": {"path": str(sidecar), "sha256": sha(sidecar)},
        "source_archive_sha256": source["source_archive"]["sha256"],
        "workspace_commit": source["workspace_commit"],
        "dependencies": source["dependencies"],
        "ros_distro": "foxy",
        "roots": {
            "patched_source": str(patched_source), "build": str(build_root),
            "install": str(install), "foxy": str(foxy_prefix),
        },
        "patched_source_before": {
            "file": str(snapshot_file), "sha256": sha(snapshot_file),
            "tree_sha256": snapshot["tree_sha256"],
        },
        "build": {
            "command": {"file": str(command_file), "sha256": sha(command_file)},
            "environment": {"file": str(environment), "sha256": sha(environment)},
        },
        "artifacts": artifacts,
        "install_closure": closure,
        "install_closure_sha256": canonical_digest(closure),
    }
    write_new_json(output, value)


def preflight_value(args):
    root, sidecar, source, workspace_mode = load_source(
        args.source_root, args.source_provenance
    )
    install = directory(args.install_prefix, "install prefix")
    foxy_prefix = directory(args.foxy_prefix, "Foxy prefix")
    manifest_path = regular(args.build_manifest, "build manifest")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    roots = manifest.get("roots")
    if not isinstance(roots, dict) or set(roots) != {"patched_source", "build", "install", "foxy"}:
        raise ValueError("build manifest roots are invalid")
    patched_source = directory(roots["patched_source"], "patched source root")
    build_root = directory(roots["build"], "build root")
    bound_install = directory(roots["install"], "bound install root")
    bound_foxy = directory(roots["foxy"], "bound Foxy root")
    if install != bound_install or foxy_prefix != bound_foxy:
        raise ValueError("requested install/Foxy roots differ from build manifest")
    if manifest_path != build_root / "build_manifest.json":
        raise ValueError("build manifest is outside its fixed build-root path")
    validate_build_roots(root, patched_source, build_root, install, foxy_prefix)
    snapshot_binding = manifest.get("patched_source_before")
    if not isinstance(snapshot_binding, dict) or set(snapshot_binding) != {"file", "sha256", "tree_sha256"}:
        raise ValueError("patched source snapshot binding is invalid")
    snapshot_file, snapshot = load_patched_snapshot(snapshot_binding["file"], patched_source)
    if (
        snapshot_file.parent != build_root
        or sha(snapshot_file) != snapshot_binding["sha256"]
        or snapshot["tree_sha256"] != snapshot_binding["tree_sha256"]
    ):
        raise ValueError("patched source snapshot binding changed")
    artifacts, closure = install_artifacts(
        root, patched_source, build_root, install, foxy_prefix
    )
    build = manifest.get("build")
    if (
        manifest.get("schema_version") != 2
        or manifest.get("source_provenance") != {"path": str(sidecar), "sha256": sha(sidecar)}
        or manifest.get("source_archive_sha256") != source["source_archive"]["sha256"]
        or manifest.get("workspace_commit") != source["workspace_commit"]
        or manifest.get("dependencies") != PINNED_DEPENDENCIES
        or manifest.get("ros_distro") != "foxy"
        or manifest.get("artifacts") != artifacts
        or manifest.get("install_closure") != closure
        or manifest.get("install_closure_sha256") != canonical_digest(closure)
        or not isinstance(build, dict)
        or set(build) != {"command", "environment"}
    ):
        raise ValueError("build manifest differs from source/install provenance")
    evidence_names = {
        "command": "build-command.txt", "environment": "build-environment.txt",
    }
    for label, filename in evidence_names.items():
        binding = build.get(label)
        if not isinstance(binding, dict) or set(binding) != {"file", "sha256"}:
            raise ValueError(f"build {label} binding is invalid")
        evidence_path = regular(binding["file"], f"build {label} evidence")
        if evidence_path != build_root / filename or sha(evidence_path) != binding["sha256"]:
            raise ValueError(f"build {label} evidence changed")
    return {
        **artifacts,
        "workspace_commit": source["workspace_commit"],
        "workspace_mode": workspace_mode,
        "source_archive_sha256": source["source_archive"]["sha256"],
        "source_sidecar_sha256": sha(sidecar),
        "build_manifest_sha256": sha(manifest_path),
        "scan_source_commit": PINNED_DEPENDENCIES["scan_planner"],
        "scan_install_prefix": str(install),
    }


def parser():
    result = argparse.ArgumentParser()
    commands = result.add_subparsers(dest="command", required=True)
    source = commands.add_parser("source")
    source.add_argument("--source-root", required=True)
    source.add_argument("--archive", required=True)
    source.add_argument("--archive-prefix", required=True)
    source.add_argument("--recorded-archive")
    source.add_argument("--workspace-commit", required=True)
    source.add_argument("--dependency", action="append", default=[])
    source.add_argument("--output", required=True)
    validate = commands.add_parser("validate-source")
    validate.add_argument("--source-root", required=True)
    validate.add_argument("--source-provenance", required=True)
    extract = commands.add_parser("extract")
    extract.add_argument("--source-provenance", required=True)
    extract.add_argument("--output-parent", required=True)
    snapshot = commands.add_parser("snapshot-patched")
    snapshot.add_argument("--patched-source-root", required=True)
    snapshot.add_argument("--output", required=True)
    build = commands.add_parser("build")
    preflight = commands.add_parser("preflight")
    for item in (build, preflight):
        item.add_argument("--source-root", required=True)
        item.add_argument("--source-provenance", required=True)
        item.add_argument("--install-prefix", required=True)
        item.add_argument("--foxy-prefix", default="/opt/ros/foxy")
    build.add_argument("--build-environment", required=True)
    build.add_argument("--build-command-file", required=True)
    build.add_argument("--patched-source-root", required=True)
    build.add_argument("--patched-source-before", required=True)
    build.add_argument("--build-root", required=True)
    build.add_argument("--output", required=True)
    preflight.add_argument("--build-manifest", required=True)
    return result


def main():
    args = parser().parse_args()
    try:
        if args.command == "source":
            command_source(args)
        elif args.command == "validate-source":
            load_source(args.source_root, args.source_provenance)
        elif args.command == "extract":
            command_extract(args)
        elif args.command == "snapshot-patched":
            command_snapshot_patched(args)
        elif args.command == "build":
            command_build(args)
        else:
            print(json.dumps(preflight_value(args), sort_keys=True))
    except (
        OSError, TypeError, ValueError, AttributeError,
        json.JSONDecodeError, tarfile.TarError,
    ) as error:
        raise SystemExit(str(error))


if __name__ == "__main__":
    main()

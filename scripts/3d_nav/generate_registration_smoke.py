#!/usr/bin/env python3
"""Generate a deterministic asymmetric PCD pair with a known source-to-target pose."""

import argparse
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = ROOT / "artifacts/3d_nav_feasibility/registration"


def generate_clouds():
    target = []
    state = 0x12345678

    def uniform():
        nonlocal state
        state = (1664525 * state + 1013904223) & 0xFFFFFFFF
        return (state >> 8) / 16777216.0

    for _ in range(700):
        x, y = 5.5 * uniform(), 3.7 * uniform()
        target.append((x, y, 0.015 * math.sin(0.7 * x + 1.3 * y)))
    for _ in range(500):
        y, z = 3.7 * uniform(), 2.4 * uniform()
        target.append((0.012 * math.sin(1.9 * y), y, z))
    for _ in range(450):
        x, z = 5.5 * uniform(), 2.4 * uniform()
        target.append((x, 3.7 + 0.01 * math.cos(1.7 * x), z))
    for _ in range(350):
        u, v = uniform(), uniform()
        x, y = 1.1 + 2.0 * u, 0.5 + 1.2 * v
        target.append((x, y, 0.25 + 0.45 * u + 0.18 * v))

    yaw = math.pi / 6.0
    cosine, sine = math.cos(yaw), math.sin(yaw)
    transform = [
        cosine,
        -sine,
        0.0,
        1.0,
        sine,
        cosine,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
    source = []
    for x, y, z in target:
        dx, dy, dz = x - 1.0, y, z
        source.append((cosine * dx + sine * dy, -sine * dx + cosine * dy, dz))
    return target, source, transform


def write_pcd(path, points):
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA ascii\n"
    )
    with path.open("w", encoding="ascii", newline="\n") as output:
        output.write(header)
        for point in points:
            output.write("{:.9f} {:.9f} {:.9f}\n".format(*point))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True, type=Path)
    args = parser.parse_args()
    output_dir = args.output_dir.resolve()
    artifact_root = ARTIFACT_ROOT.resolve()
    if ROOT.as_posix() == "/home/nvidia/Go2_Nav_ws" or artifact_root not in output_dir.parents:
        raise SystemExit("output must be below the staging registration artifact directory")
    output_dir.mkdir(parents=True, exist_ok=False)
    target, source, transform = generate_clouds()
    write_pcd(output_dir / "target.pcd", target)
    write_pcd(output_dir / "source.pcd", source)
    (output_dir / "expected.json").write_text(
        json.dumps(
            {
                "transform_direction": "source_to_target",
                "T_target_source": transform,
                "translation_m": [1.0, 0.0, 0.0],
                "yaw_deg": 30.0,
            },
            separators=(",", ":"),
        )
        + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()

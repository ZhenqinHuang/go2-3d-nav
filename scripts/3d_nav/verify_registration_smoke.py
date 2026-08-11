#!/usr/bin/env python3
"""Verify the fixed synthetic smoke truth and registration accuracy."""

import argparse
import json
import math
from pathlib import Path


def matrix_yaw(transform):
    return math.atan2(transform[4], transform[0])


def verify(expected, result, translation_limit_m=0.05, yaw_limit_deg=1.0):
    truth = expected.get("T_target_source")
    if (
        expected.get("transform_direction") != "source_to_target"
        or expected.get("translation_m") != [1.0, 0.0, 0.0]
        or expected.get("yaw_deg") != 30.0
        or not isinstance(truth, list)
        or len(truth) != 16
        or [truth[index] for index in (3, 7, 11)] != [1.0, 0.0, 0.0]
        or abs(math.degrees(matrix_yaw(truth)) - 30.0) > 1e-9
    ):
        raise ValueError("expected.json must declare the exact smoke transform (1,0,0)+30deg yaw")
    transform = result.get("transform")
    if (
        result.get("transform_direction") != "source_to_target"
        or not result.get("coarse_converged")
        or not result.get("fine_converged")
        or not isinstance(transform, list)
        or len(transform) != 16
    ):
        raise ValueError("registration did not return a converged source-to-target transform")

    translation_error = math.sqrt(
        sum((transform[index] - truth[index]) ** 2 for index in (3, 7, 11))
    )
    yaw_error = abs(
        math.atan2(
            math.sin(matrix_yaw(transform) - matrix_yaw(truth)),
            math.cos(matrix_yaw(transform) - matrix_yaw(truth)),
        )
    )
    yaw_error_deg = math.degrees(yaw_error)
    if translation_error >= translation_limit_m or yaw_error_deg >= yaw_limit_deg:
        raise ValueError("smoke transform exceeds 0.05m/1deg accuracy limits")
    return {
        "verified": True,
        "transform_direction": "source_to_target",
        "translation_error_m": translation_error,
        "yaw_error_deg": yaw_error_deg,
        "translation_limit_m": translation_limit_m,
        "yaw_limit_deg": yaw_limit_deg,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--expected", required=True, type=Path)
    parser.add_argument("--result", required=True, type=Path)
    args = parser.parse_args()
    expected = json.loads(args.expected.read_text(encoding="utf-8"))
    result = json.loads(args.result.read_text(encoding="utf-8"))
    print(json.dumps(verify(expected, result), separators=(",", ":")))


if __name__ == "__main__":
    main()

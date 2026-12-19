#!/usr/bin/env python3
"""Compare simulator replay traces emitted by a backend test harness.

Each input is JSON-lines with at least `t` and any of `pose`, `odom`, `imu`, and `lidar`.
The comparator deliberately checks the common contract, not simulator internals.
"""

import argparse
import json
import math
from pathlib import Path


def load(path: Path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def distance(a, b):
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return abs(a - b)
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return max((distance(x, y) for x, y in zip(a, b)), default=0.0)
    raise ValueError(f"incomparable values: {a!r}, {b!r}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("webots", type=Path)
    parser.add_argument("mujoco", type=Path)
    parser.add_argument("--atol", type=float, default=0.03)
    args = parser.parse_args()
    left, right = load(args.webots), load(args.mujoco)
    if len(left) != len(right):
        raise SystemExit(f"sample count differs: Webots={len(left)} MuJoCo={len(right)}")

    checked = 0
    for index, (w, m) in enumerate(zip(left, right)):
        if abs(float(w["t"]) - float(m["t"])) > args.atol:
            raise SystemExit(f"timestamp mismatch at sample {index}: {w['t']} != {m['t']}")
        for key in ("pose", "odom", "imu", "lidar"):
            if key not in w or key not in m:
                continue
            error = distance(w[key], m[key])
            if not math.isfinite(error) or error > args.atol:
                raise SystemExit(f"{key} mismatch at sample {index}: error={error} > {args.atol}")
            checked += 1
    print(f"trace parity OK: {len(left)} samples, {checked} fields, atol={args.atol}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

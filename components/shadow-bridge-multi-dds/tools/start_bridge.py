#!/usr/bin/env python3
"""Select a backend without rewriting the operator's bridge configuration."""

import argparse
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--simulator", choices=["webots", "mujoco", "habitat", "isaac"], required=True
    )
    parser.add_argument(
        "--external", action="store_true", help="connect to an already started adapter"
    )
    parser.add_argument(
        "--check", action="store_true", help="test ThreeRooms without Ice or DDS"
    )
    args = parser.parse_args()
    engine = args.simulator
    os.chdir(ROOT)
    runtime = Path(".runtime")
    runtime.mkdir(exist_ok=True)
    if args.check and engine == "webots":
        parser.error("Webots requires a running world and supervisor")
    if args.check and engine == "mujoco":
        return subprocess.call(
            ["bin/scene_smoke", "models/scenarios/threerooms-piso-living-mujoco.xml"]
        )
    remote = engine in ("habitat", "isaac")
    if remote and not (runtime / "scene/scene.json").exists():
        parser.error("Generate the apartment with tools/export_remote_scene.py first")
    with tempfile.TemporaryDirectory(dir=runtime, prefix="session-") as session:
        folder = Path(os.path.relpath(session))
        endpoint = runtime / "ipc/bridge.sock"
        child = None
        bridge = None
        try:
            if engine == "habitat" and not args.external:
                # The client and adapter share the same working directory.
                endpoint = folder / "adapter.sock"
                child = subprocess.Popen(
                    [
                        str(runtime / "habitat/bin/python"),
                        "adapters/server.py",
                        engine,
                        "--once",
                        "--socket",
                        str(endpoint),
                    ],
                    start_new_session=True,
                )
                deadline = time.monotonic() + 60
                while not endpoint.is_socket():
                    if child.poll() is not None or time.monotonic() > deadline:
                        raise SystemExit("Habitat failed to become ready")
                    time.sleep(0.05)
            if remote and not endpoint.is_socket():
                parser.error(
                    f"Start the {engine} adapter first (see adapters/README.md)"
                )
            if args.check:
                command = ["bin/check_remote", engine, str(endpoint), ".runtime/scene"]
            else:
                config = Path("etc/config.toml").read_text()
                config, n = re.subn(
                    r"^Backend\s*=.*$", f'Backend = "{engine}"', config, flags=re.M
                )
                if n != 1:
                    parser.error("Expected one Backend in etc/config.toml")
                if remote:
                    config, n = re.subn(
                        r"^Socket\s*=.*$", f'Socket = "{endpoint}"', config, flags=re.M
                    )
                    if n != 1:
                        parser.error("Expected one Remote.Socket")
                path = folder / "config.toml"
                path.write_text(config)
                command = ["bin/shadow_bridge_dds", str(path)]
            bridge = subprocess.Popen(command, start_new_session=True)
            return bridge.wait()
        finally:
            for proc in (bridge, child):
                if proc is not None and proc.poll() is None:
                    if proc is bridge:
                        proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
                        proc.wait(timeout=5)


if __name__ == "__main__":

    def interrupted(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupted)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)

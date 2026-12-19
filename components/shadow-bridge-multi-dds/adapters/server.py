"""Shadow local simulator protocol v1. One client, one bounded frame slot."""

import argparse
import hashlib
import json
import math
import mmap
import tempfile
import os
from pathlib import Path
import socket
import numpy as np

# RGB8, registered optical-axis F32 depth in metres, panoramic RGB8.
FRAME_BYTES = 1280 * 720 * 7 + 1920 * 960 * 3


class Drive:
    """Shared planar differential drive for sensor comparisons."""

    def __init__(self, spec):
        self.spec = spec
        self.pose = [*spec["spawn"], 0.0]
        self.doors = [dict(d) for d in spec["doors"]]
        self.time = 0
        self.v = 0
        self.wheels = [0.0, 0.0]
        self.boxes = np.array(spec["obstacles"], dtype=float)
        self.boxes = np.vstack((self.boxes, np.zeros((len(self.doors), 6))))
        for i, d in enumerate(self.doors):
            self.door(i, d["angle"])

    def door(self, i, angle):
        d = self.doors[i]
        d["angle"] = angle
        a = d["yaw"] + angle
        c, s = math.cos(a), math.sin(a)
        x, y, _ = d["pivot"]
        self.boxes[i - len(self.doors)] = [
            x + 0.026 * c - 0.475 * s,
            y + 0.026 * s + 0.475 * c,
            0.025,
            0.475,
            c,
            s,
        ]

    def collision(self, x, y):
        bx, by, hx, hy, c, s = self.boxes.T
        u, v = x - bx, y - by
        dx = np.maximum(np.abs(c * u + s * v) - hx, 0)
        dy = np.maximum(np.abs(c * v - s * u) - hy, 0)
        return bool(np.any(dx * dx + dy * dy < self.spec["clearance"] ** 2))

    def step(self, dt, left, right):
        x, y, z, yaw = self.pose
        speed = self.spec["radius"] * (left + right) / 2
        omega = self.spec["radius"] * (right - left) / self.spec["track"]
        mid = yaw + omega * dt / 2
        dx, dy = -speed * math.sin(mid) * dt, speed * math.cos(mid) * dt
        if self.collision(x + dx, y + dy):
            dx = dy = speed = 0.0
        self.pose = [x + dx, y + dy, z, yaw + omega * dt]
        self.wheels[0] += left * dt
        self.wheels[1] += right * dt
        self.time += dt
        acc = (speed - self.v) / dt
        self.v = speed
        return dict(
            pose=self.pose,
            time=self.time,
            velocity=[dx / dt, dy / dt, omega],
            acceleration=[-speed * omega, acc, 9.81],
            wheels=self.wheels,
        )


def session(conn, renderer, spec, identity):
    state = Drive(spec)
    with tempfile.TemporaryFile(dir="/dev/shm") as backing:
        fd = backing.fileno()
        os.ftruncate(fd, FRAME_BYTES)
        frames = mmap.mmap(fd, FRAME_BYTES)
        socket.send_fds(conn, [identity], [fd])
    with frames:
        while True:
            packet = conn.recv(4096)
            if not packet:
                return
            req = json.loads(packet)
            op = req["op"]
            result = {}
            if op == "reset":
                state = Drive(spec)
            elif op == "step":
                result = state.step(req["ms"] * 0.001, *req["speed"])
            elif op == "pose":
                # Teleport (tour starts): planar pose x, y, z, yaw; the drive comes to rest.
                state.pose = [float(v) for v in req["pose"]]
                state.v = 0.0
            elif op == "door":
                state.door(req["index"], req["angle"])
            elif op == "capture":
                images = renderer.render(state.pose, state.doors)
                frames.seek(0)
                for data, shape, dtype in zip(
                    images,
                    [(720, 1280, 3), (720, 1280), (960, 1920, 3)],
                    [np.uint8, np.float32, np.uint8],
                ):
                    if data.shape != shape or data.dtype != dtype:
                        raise ValueError(f"Bad frame {data.shape} {data.dtype}")
                    frames.write(memoryview(np.ascontiguousarray(data)))
                if frames.tell() != FRAME_BYTES:
                    raise ValueError("Incomplete frames")
            else:
                raise ValueError("Invalid operation")
            conn.sendall(json.dumps(result, allow_nan=False).encode())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("engine", choices=["habitat", "isaac"])
    parser.add_argument("--scene", type=Path, default=Path(".runtime/scene"))
    parser.add_argument("--socket", type=Path, default=Path(".runtime/ipc/bridge.sock"))
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--group-socket", action="store_true")
    args = parser.parse_args()
    args.socket.parent.mkdir(parents=True, exist_ok=True)
    path = args.scene.resolve()
    data = (path / "scene.json").read_bytes()
    spec = json.loads(data)
    if spec["version"] != 1:
        raise ValueError("Unsupported scene version")
    identity = f"shadow/1 {args.engine} {hashlib.sha256(data).hexdigest()}".encode()
    if args.engine == "habitat":
        from habitat_adapter import Habitat as Renderer
    else:
        from isaac_adapter import Isaac as Renderer
    renderer = Renderer(path, spec)
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as server:
            os.umask(0o007 if args.group_socket else 0o077)
            server.bind(str(args.socket))
            try:
                server.listen(1)
                print("READY", identity.decode(), args.socket, flush=True)
                while True:
                    conn, _ = server.accept()
                    with conn:
                        try:
                            session(conn, renderer, spec, identity)
                        except (ConnectionResetError, BrokenPipeError):
                            pass
                    if args.once:
                        break
            finally:
                args.socket.unlink(missing_ok=True)
    finally:
        renderer.close()


if __name__ == "__main__":
    main()

"""Isaac Sim 5.1 camera adapter. Import Kit modules only after SimulationApp."""

import math
import numpy as np


def cube_mapping(side=480):
    # Camera local axes are right, up and back. The centre of the panorama
    # is robot +Y and azimuth increases towards +X.
    az = (np.arange(4 * side) + 0.5) * math.pi / (2 * side) - math.pi
    el = math.pi / 2 - (np.arange(2 * side) + 0.5) * math.pi / (2 * side)
    xy = np.cos(el[:, None])
    rays = np.stack(
        [
            xy * np.sin(az),
            xy * np.cos(az),
            np.broadcast_to(np.sin(el[:, None]), (2 * side, 4 * side)),
        ],
        axis=2,
    ).astype(np.float32)
    for axis in np.vstack((np.eye(3), -np.eye(3))):
        up = np.array([0, 0, 1]) if axis[2] == 0 else np.array([0, -axis[2], 0])
        right = np.cross(axis, up)
        basis = np.column_stack((right, up, -axis))
        mask = (np.argmax(abs(rays), axis=2) == np.argmax(abs(axis))) & (
            (rays @ axis) > 0
        )
        xyz = rays[mask] @ basis
        uv = xyz[:, :2] / (-xyz[:, 2, None]) * [1, -1]
        idx = np.clip(((uv + 1) * side / 2).astype(int), 0, side - 1)
        yield basis, np.flatnonzero(mask), idx[:, 1] * side + idx[:, 0]


class Isaac:
    def __init__(self, path, spec):
        from isaacsim import SimulationApp

        self.app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
        from isaacsim.core.api import World
        from isaacsim.core.utils.stage import open_stage
        from isaacsim.sensors.camera import Camera
        from scipy.spatial.transform import Rotation

        self.rotation = Rotation
        if not open_stage(str(path / "apartment.usdc")):
            raise RuntimeError("Cannot load apartment.usdc")
        self.world = World(stage_units_in_meters=1.0)
        self.stage = self.world.stage
        self.spec = spec
        self.mapping = list(cube_mapping())
        self.cameras = []
        z = spec["cameras"]["zed"]
        for i in range(7):
            size = (1280, 720) if not i else (480, 480)
            cam = Camera(
                prim_path=f"/World/Sensor_{i}", name=f"shadow_{i}", resolution=size
            )
            self.cameras.append(cam)
        self.world.reset()
        for i, cam in enumerate(self.cameras):
            cam.initialize()
            cam.set_clipping_range(0.03, 100.0)
            cam.set_focal_length(1.0)
            cam.set_horizontal_aperture(1280 / z["focal"] if not i else 2.0)
            cam.set_vertical_aperture(720 / z["focal"] if not i else 2.0)
        self.cameras[0].add_distance_to_image_plane_to_frame()
        self.warm = True

    def render(self, pose, doors):
        for d in doors:
            attr = self.stage.GetPrimAtPath("/World/" + d["id"]).GetAttribute(
                "xformOp:rotateZ"
            )
            attr.Set(math.degrees(d["yaw"] + d["angle"]))
        rot = self.rotation.from_euler("z", pose[3]).as_matrix()
        for i, cam in enumerate(self.cameras):
            mount = self.spec["cameras"]["ricoh" if i else "zed"]["pos"]
            basis = (
                self.mapping[i - 1][0]
                if i
                else np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
            )
            q = self.rotation.from_matrix(rot @ basis).as_quat()
            cam.set_world_pose(
                position=np.asarray(pose[:3]) + rot @ mount,
                orientation=np.roll(q, 1),
                camera_axes="usd",
            )
        for _ in range(12 if self.warm else 2):
            self.world.step(render=True)
        self.warm = False
        pano = np.empty((960 * 1920, 3), np.uint8)
        for cam, (_, dst, src) in zip(self.cameras[1:], self.mapping):
            pano[dst] = cam.get_rgb().reshape(-1, 3)[src]
        depth = np.asarray(self.cameras[0].get_depth(), dtype=np.float32).reshape(
            720, 1280
        )
        return self.cameras[0].get_rgb(), depth, pano.reshape(960, 1920, 3)

    def close(self):
        self.app.close()

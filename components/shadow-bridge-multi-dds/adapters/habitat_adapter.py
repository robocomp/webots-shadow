"""Habitat-Sim sensor rig. RoboComp XYZ -> Habitat X,Z,-Y."""

import math
import os

os.environ.setdefault("HABITAT_SIM_LOG", "quiet")
os.environ.setdefault("MAGNUM_LOG", "quiet")
import habitat_sim as h
import numpy as np
import magnum as mn
from habitat_sim.utils.common import quat_from_angle_axis


def position(p):
    return mn.Vector3(p[0], p[2], -p[1])


def rotation(yaw):
    return quat_from_angle_axis(yaw, np.array([0.0, 1.0, 0.0]))


class Habitat:
    def __init__(self, path, spec):
        cfg = h.SimulatorConfiguration()
        cfg.scene_id = str(path / "apartment.stage_config.json")
        cfg.enable_physics = True
        cfg.load_semantic_mesh = False
        agent = h.agent.AgentConfiguration()
        sensors = []
        for name in ("zed", "depth", "ricoh"):
            pano = name == "ricoh"
            cam = spec["cameras"]["ricoh" if pano else "zed"]
            sensor = (
                h.sensor.EquirectangularSensorSpec() if pano else h.CameraSensorSpec()
            )
            sensor.uuid = name
            sensor.sensor_type = (
                h.SensorType.DEPTH if name == "depth" else h.SensorType.COLOR
            )
            sensor.resolution = cam["shape"]
            sensor.position = position(cam["pos"])
            sensor.near = 0.03
            sensor.far = 100
            if not pano:
                sensor.hfov = math.degrees(
                    2 * math.atan(cam["shape"][1] / (2 * cam["focal"]))
                )
            sensors.append(sensor)
        agent.sensor_specifications = sensors
        self.sim = h.Simulator(h.Configuration(cfg, [agent]))
        self.objects = {}
        manager = self.sim.get_object_template_manager()
        for door in spec["doors"]:
            key = door["id"]
            asset = str(path / (key + ".glb"))
            template = manager.create_template(asset, False)
            template.compute_COM_from_shape = False
            template.com = mn.Vector3()
            idx = manager.register_template(template, key)
            obj = self.sim.get_rigid_object_manager().add_object_by_template_id(idx)
            obj.motion_type = h.physics.MotionType.KINEMATIC
            obj.translation = position(door["pivot"])
            self.objects[key] = obj

    def render(self, pose, doors):
        for door in doors:
            angle = door["yaw"] + door["angle"]
            self.objects[door["id"]].rotation = mn.Quaternion.rotation(
                mn.Rad(angle), mn.Vector3.y_axis()
            )
        s = h.AgentState()
        s.position = position(pose)
        s.rotation = rotation(pose[3])
        self.sim.get_agent(0).set_state(s)
        frames = self.sim.get_sensor_observations()
        depth = frames["depth"]
        depth[(depth <= 0) | (depth >= 99.99)] = np.inf
        return frames["zed"][:, :, :3], depth, frames["ricoh"][:, :, :3]

    def close(self):
        self.sim.close()

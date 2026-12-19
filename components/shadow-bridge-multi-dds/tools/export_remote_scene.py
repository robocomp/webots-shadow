"""Export the assembled ThreeRooms MJCF into a shared metric scene and render assets."""

import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import trimesh as tm

ROOT = Path(__file__).resolve().parents[1]
RX = tm.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])


def vec(node, key, default="0 0 0"):
    return np.fromstring(node.get(key, default), sep=" ")


def transform(node):
    if "quat" in node.attrib:
        m = tm.transformations.quaternion_matrix(vec(node, "quat"))
    elif "axisangle" in node.attrib:
        a = vec(node, "axisangle")
        m = tm.transformations.rotation_matrix(a[3], a[:3])
    else:
        m = tm.transformations.euler_matrix(*vec(node, "euler"), axes="rxyz")
    m[:3, 3] = vec(node, "pos")
    return m


def calibration(path):
    nodes = json.loads(path.read_text())["DSRModel"]["symbols"]
    body = next(n for n in nodes.values() if n["name"] == "body")
    cameras = {}
    for link in body["links"]:
        node = nodes[str(link["dst"])]
        name = node["name"]
        if link["label"] != "RT" or name not in ("zed", "ricoh"):
            continue
        attrs = {
            k: v["value"] for k, v in node["attribute"].items() if k.startswith("cam_")
        }
        mount = link["linkAttribute"]
        if any(mount["rt_rotation_euler_xyz"]["value"]):
            raise ValueError("This Shadow profile requires aligned camera mounts")
        shape = [attrs["cam_rgb_height"], attrs["cam_rgb_width"]]
        if name == "zed":
            if (
                shape != [720, 1280]
                or attrs["cam_depthFactor"] != 1
                or [attrs["cam_depth_height"], attrs["cam_depth_width"]] != shape
                or len(
                    {
                        attrs["cam_" + t + "_focal" + a]
                        for t in ("rgb", "depth")
                        for a in "xy"
                    }
                )
                != 1
            ):
                raise ValueError("Unsupported registered ZED profile")
        elif (
            shape != [960, 1920]
            or attrs["cam_projection"] != "equirectangular"
            or attrs["cam_equirect_azimuth_sign"] != 1
            or attrs["cam_equirect_azimuth_offset"] != 0
        ):
            raise ValueError("Unsupported Ricoh profile")
        cameras[name] = dict(
            pos=mount["rt_translation"]["value"],
            shape=shape,
            focal=attrs.get("cam_rgb_focalx"),
        )
    if len(cameras) != 2:
        raise ValueError("Missing camera mounts")
    return cameras


def export(source, graph, out, usd):
    out.mkdir(exist_ok=True, parents=True)
    root = ET.parse(source)
    world = root.find("worldbody")
    assets = root.find("asset")
    meshes = {n.get("name"): n for n in assets.findall("mesh")}
    mats = {n.get("name"): n for n in assets.findall("material")}
    textures = {
        n.get("name"): source.parent / n.get("file") for n in assets.findall("texture")
    }
    meshdir = source.parent / root.find("compiler").get("meshdir")
    robot = world.find("body[@name='shadow']")
    wheels = [
        robot.find(f"body[@name='wheel_{side}_body']") for side in ("left", "right")
    ]
    spec = dict(
        version=1,
        clearance=abs(vec(wheels[1], "pos")[0])
        + vec(wheels[1].find("geom"), "size")[1],
        spawn=vec(robot, "pos").tolist(),
        radius=vec(wheels[0].find("geom"), "size")[0],
        track=vec(wheels[1], "pos")[0] - vec(wheels[0], "pos")[0],
        cameras=calibration(graph),
        graph_hash=hashlib.sha256(graph.read_bytes()).hexdigest(),
        doors=[],
        obstacles=[],
        lidars={
            name: transform(robot.find(f"site[@name='{name}']")).tolist()
            for name in ("helios", "bpearl")
        },
    )
    spec["lights"] = [
        dict(pos=vec(light, "pos").tolist(), rgb=vec(light, "diffuse").tolist())
        for light in world.findall("light")
    ]
    render = {}
    for group in [world, *world.findall("body")]:
        name = group.get("name", "apartment")
        if group is robot:
            continue
        if group is not world:
            hinge = group.find("joint")
            frame = world.find(f"site[@name='{name}_frame']")
            ref = float(hinge.get("ref"))
            spec["doors"].append(
                dict(
                    id=name,
                    angle=ref,
                    pivot=vec(group, "pos").tolist(),
                    yaw=vec(group, "euler")[2] - ref,
                    frame=[*vec(frame, "pos")[:2], vec(frame, "euler")[2]],
                )
            )
        scene = tm.Scene()
        triangles = []
        for i, g in enumerate(group.findall("geom")):
            kind = g.get("type")
            if kind == "plane":
                continue
            size = vec(g, "size")
            matrix = transform(g)
            mat = mats.get(g.get("material"), g)
            color = np.rint(255 * vec(mat, "rgba", "1 1 1 1")).astype(np.uint8)
            if kind == "mesh":
                asset = meshes[g.get("mesh")]
                m = tm.load(
                    meshdir / asset.get("file"),
                    force="mesh",
                    process=False,
                    skip_materials=True,
                )
                m.apply_scale(vec(asset, "scale", "1 1 1"))
            elif kind == "box":
                m = tm.creation.box(2 * size)
            elif kind == "ellipsoid":
                m = tm.creation.icosphere(subdivisions=2)
                m.apply_scale(size)
            elif kind == "cylinder":
                m = tm.creation.cylinder(size[0], 2 * size[1], sections=48)
            elif kind == "capsule":
                a, b = vec(g, "fromto").reshape(2, 3)
                m = tm.creation.capsule(
                    radius=size[0], height=np.linalg.norm(b - a), count=[12, 12]
                )
                matrix = tm.geometry.align_vectors([0, 0, 1], b - a)
                matrix[:3, 3] = (a + b) / 2
            else:
                raise ValueError(kind)
            m.apply_transform(matrix)
            if g.get("contype") != "0":
                triangles.append(m.triangles)
                if group is world and m.bounds[0, 2] < 0.79 and m.bounds[1, 2] > 0.04:
                    if kind == "box" and abs(matrix[2, 2] - 1) < 1e-6:
                        obstacle = [*matrix[:2, 3], *size[:2], *matrix[:2, 0]]
                    else:
                        obstacle = [*m.bounds.mean(0)[:2], *m.extents[:2] / 2, 1.0, 0.0]
                    spec["obstacles"].append(obstacle)
            if color[3] < 5:
                continue
            uv = getattr(m.visual, "uv", None)
            tex = mat.get("texture")
            if tex and uv is not None:
                uv = uv * vec(mat, "texrepeat", "1 1")
                material = tm.visual.material.PBRMaterial(
                    baseColorTexture=Image.open(textures[tex]),
                    doubleSided=True,
                    metallicFactor=0,
                    roughnessFactor=0.85,
                )
                m.visual = tm.visual.TextureVisuals(uv=uv, material=material)
            else:
                m.visual = tm.visual.ColorVisuals(mesh=m, face_colors=color)
            scene.add_geometry(m, geom_name=f"part_{i}", node_name=f"part_{i}")
        np.concatenate(triangles).astype("<f4").tofile(out / (name + ".tri"))
        render[name] = scene
        glb = scene.copy()
        # Habitat multiplies vertex-only surfaces by a brown fallback material.
        # Use explicit matte paint for the Webots plaster and trim.
        for i, g in enumerate(group.findall("geom")):
            paint = {
                "wall_material": [229, 227, 225, 255],
                "trim_material": [240, 239, 237, 255],
            }.get(g.get("material"))
            if g.get("name") == "ceiling":
                paint = [245, 244, 241, 255]
            part = glb.geometry.get(f"part_{i}")
            if part is None or part.visual.kind == "texture":
                continue
            if paint is None:
                paint = part.visual.face_colors[0].tolist()
            part.visual = tm.visual.TextureVisuals(
                material=tm.visual.material.PBRMaterial(
                    baseColorFactor=paint,
                    metallicFactor=0,
                    roughnessFactor=1,
                    doubleSided=True,
                )
            )
        glb.apply_transform(RX)
        glb.export(out / (name + ".glb"))
    (out / "apartment.stage_config.json").write_text(
        '{"render_asset":"apartment.glb","collision_asset":"apartment.glb","up":[0,1,0],"front":[0,0,-1],"requires_lighting":false}'
    )
    if usd:
        from export_usd import write_usd

        write_usd(out, spec, render)
    (out / "scene.json").write_text(json.dumps(spec, indent=2, default=float))
    print("Exported", out, list(render))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--model",
        type=Path,
        default=ROOT / "models/scenarios/threerooms-piso-living-mujoco.xml",
    )
    parser.add_argument(
        "--graph",
        type=Path,
        default=ROOT.parents[2] / "active_inference/robot_concept/shadow.json",
    )
    parser.add_argument("--output", type=Path, default=ROOT / ".runtime/scene")
    parser.add_argument("--usd", action="store_true")
    args = parser.parse_args()
    export(args.model, args.graph, args.output, args.usd)

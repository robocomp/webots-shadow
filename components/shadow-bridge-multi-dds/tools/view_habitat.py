#!/usr/bin/env python3
"""Prepare a spawn-centered, lit ThreeRooms viewer bundle and launch habitat-viewer.

The shared export in .runtime/scene keeps RoboComp world coordinates and unlit
flat shading for sensor parity with habitat_adapter.py. Bare `habitat-viewer`
starts at (0, 0, 0), which lies on the apartment's south-east exterior corner,
and does not load the separate DOOR_*.glb assets. This launcher writes a small
derived bundle under .runtime/scene/viewer with the spawn shifted to the origin,
doors placed at their pivots (COM=[0,0,0]), room lighting, and a navmesh.
"""

import argparse
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def shift_glb(src: Path, dst: Path, shift: list) -> None:
    """Copy src GLB to dst with a translation applied to the root scene node."""
    data = src.read_bytes()
    magic, version, _ = struct.unpack_from("<III", data, 0)
    if magic != 0x46546C67:
        raise ValueError(f"Not a binary glTF file: {src}")
    chunk_len, chunk_type = struct.unpack_from("<II", data, 12)
    gltf = json.loads(data[20 : 20 + chunk_len])
    scene_idx = gltf.get("scene", 0)
    roots = gltf["scenes"][scene_idx]["nodes"]
    if len(roots) != 1:
        raise ValueError(f"Expected single root node in {src}, got {len(roots)}")
    node = gltf["nodes"][roots[0]]
    if "matrix" in node:
        m = list(node["matrix"])
        m[12] += shift[0]
        m[13] += shift[1]
        m[14] += shift[2]
        node["matrix"] = m
    else:
        t = list(node.get("translation", [0.0, 0.0, 0.0]))
        node["translation"] = [t[0] + shift[0], t[1] + shift[1], t[2] + shift[2]]
    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    json_bytes += b" " * ((-len(json_bytes)) % 4)
    rest = data[20 + chunk_len :]
    total = 12 + 8 + len(json_bytes) + len(rest)
    dst.write_bytes(
        struct.pack("<IIIII", magic, version, total, len(json_bytes), chunk_type)
        + json_bytes
        + rest
    )


def build_navmesh(habitat_python: Path, viewer_dir: Path, dataset: Path) -> bool:
    navmesh_path = viewer_dir / "apartment.navmesh"
    code = f"""
import habitat_sim as h, magnum as mn
cfg = h.SimulatorConfiguration()
cfg.scene_dataset_config_file = {str(dataset.resolve())!r}
cfg.scene_id = "apartment.scene_instance.json"
cfg.enable_physics = True
sim = h.Simulator(h.Configuration(cfg, [h.agent.AgentConfiguration()]))
try:
    nm = h.NavMeshSettings()
    nm.set_defaults()
    nm.agent_radius = 0.25
    nm.agent_height = 1.5
    nm.agent_max_climb = 0.1
    nm.include_static_objects = False
    ok = sim.recompute_navmesh(sim.pathfinder, nm)
    if ok:
        sim.pathfinder.save_nav_mesh({str(navmesh_path.resolve())!r})
        print("NavMesh saved:", sim.pathfinder.is_navigable(mn.Vector3(0, 0, 0)))
    else:
        raise SystemExit(1)
finally:
    sim.close()
"""
    res = subprocess.run([str(habitat_python), "-c", code], check=False)
    return res.returncode == 0 and navmesh_path.exists()


def prepare_bundle(scene_dir: Path, habitat_python: Path, unlit: bool, force: bool) -> tuple:
    scene_json = scene_dir / "scene.json"
    apt_glb = scene_dir / "apartment.glb"
    if not scene_json.exists() or not apt_glb.exists():
        raise SystemExit("Run tools/export_remote_scene.py first.")
    spec = json.loads(scene_json.read_text())
    viewer_dir = scene_dir / "viewer"
    viewer_dir.mkdir(parents=True, exist_ok=True)
    dataset = viewer_dir / "apartment.scene_dataset_config.json"
    navmesh = viewer_dir / "apartment.navmesh"
    mode_file = viewer_dir / ".mode"
    mode = "unlit" if unlit else "lit"

    sources = [scene_json, apt_glb] + [
        scene_dir / f"{d['id']}.glb" for d in spec["doors"]
    ]
    newest_src = max(p.stat().st_mtime for p in sources)
    stale = (
        force
        or not dataset.exists()
        or not mode_file.exists()
        or mode_file.read_text().strip() != mode
        or dataset.stat().st_mtime < newest_src
    )
    if stale:
        sx, sy, sz = spec["spawn"]
        shift = [-sx, -sz, sy]
        shift_glb(apt_glb, viewer_dir / "apartment.glb", shift)

        lights = {}
        for i, light in enumerate(spec.get("lights", [])):
            p = light["pos"]
            rgb = light["rgb"]
            peak = max(rgb) or 1.0
            # Keep point lights clear of the ceiling so they do not blow out hotspots.
            lights[str(i)] = {
                "type": "point",
                "position": [p[0] + shift[0], min(p[2], 2.15) + shift[1], -p[1] + shift[2]],
                "intensity": float(min(peak * 0.25, 0.45)),
                "color": [rgb[0] / peak, rgb[1] / peak, rgb[2] / peak],
            }
        # Soft cross-directional fill keeps unshadowed plaster corners legible.
        lights["fill_a"] = {
            "type": "directional",
            "direction": [0.4, -0.7, -0.6],
            "intensity": 0.55,
            "color": [1.0, 0.99, 0.97],
        }
        lights["fill_b"] = {
            "type": "directional",
            "direction": [-0.5, -0.5, 0.7],
            "intensity": 0.35,
            "color": [0.95, 0.97, 1.0],
        }
        lights["fill_up"] = {
            "type": "directional",
            "direction": [0.0, 1.0, 0.0],
            "intensity": 0.25,
            "color": [0.98, 0.98, 0.98],
        }
        (viewer_dir / "apartment.lighting_config.json").write_text(
            json.dumps({"positive_intensity_scale": 1.45, "lights": lights}, indent=2)
        )

        lit = not unlit
        (viewer_dir / "apartment.stage_config.json").write_text(
            json.dumps(
                {
                    "render_asset": "apartment.glb",
                    "collision_asset": "apartment.glb",
                    "up": [0, 1, 0],
                    "front": [0, 0, -1],
                    "requires_lighting": lit,
                },
                indent=2,
            )
        )
        door_configs = []
        object_instances = []
        for d in spec["doors"]:
            did = d["id"]
            cfg_name = f"{did}.object_config.json"
            door_configs.append(cfg_name)
            door_glb = str((scene_dir / f"{did}.glb").resolve())
            (viewer_dir / cfg_name).write_text(
                json.dumps(
                    {
                        "render_asset": door_glb,
                        "collision_asset": door_glb,
                        "up": [0, 1, 0],
                        "front": [0, 0, -1],
                        "COM": [0, 0, 0],
                        "requires_lighting": lit,
                    },
                    indent=2,
                )
            )
            p = d["pivot"]
            angle = d["yaw"] + d["angle"]
            object_instances.append(
                {
                    "template_name": did,
                    "translation": [p[0] + shift[0], p[2] + shift[1], -p[1] + shift[2]],
                    "rotation": [math.cos(angle / 2), 0.0, math.sin(angle / 2), 0.0],
                    "motion_type": "KINEMATIC",
                }
            )
        scene_instance = {
            "stage_instance": {"template_name": "apartment"},
            "object_instances": object_instances,
        }
        if lit:
            scene_instance["default_lighting"] = "apartment"
        (viewer_dir / "apartment.scene_instance.json").write_text(
            json.dumps(scene_instance, indent=2)
        )
        dataset.write_text(
            json.dumps(
                {
                    "stages": {"paths": {".json": ["apartment.stage_config.json"]}},
                    "objects": {"paths": {".json": door_configs}},
                    "light_setups": {"paths": {".json": ["apartment.lighting_config.json"]}},
                    "scene_instances": {"paths": {".json": ["apartment.scene_instance.json"]}},
                },
                indent=2,
            )
        )
        mode_file.write_text(mode + "\n")
        if habitat_python.exists():
            build_navmesh(habitat_python, viewer_dir, dataset)
        elif navmesh.exists():
            navmesh.unlink()
    elif not navmesh.exists() and habitat_python.exists():
        build_navmesh(habitat_python, viewer_dir, dataset)

    return dataset, navmesh if navmesh.exists() else None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=ROOT / ".runtime/scene")
    parser.add_argument("--unlit", action="store_true", help="disable lighting")
    parser.add_argument("--rebuild", action="store_true", help="rebuild viewer bundle")
    parser.add_argument(
        "--prepare-only", action="store_true", help="generate bundle without launching viewer"
    )
    parser.add_argument("viewer_args", nargs=argparse.REMAINDER)
    args = parser.parse_args()

    runtime = ROOT / ".runtime"
    dataset, navmesh = prepare_bundle(
        args.scene, runtime / "habitat/bin/python", args.unlit, args.rebuild
    )
    if args.prepare_only:
        print("Prepared", dataset)
        if navmesh:
            print("NavMesh", navmesh)
        return 0

    viewer = runtime / "habitat-gui/bin/habitat-viewer"
    if not viewer.exists():
        raise SystemExit(
            f"Missing {viewer}. Install habitat-sim with GUI into .runtime/habitat-gui."
        )
    cmd = [str(viewer), "--dataset", str(dataset)]
    if navmesh is not None:
        cmd += ["--navmesh-file", str(navmesh)]
    else:
        cmd.append("--disable-navmesh")
    extra = args.viewer_args
    if extra and extra[0] == "--":
        extra = extra[1:]
    cmd += extra + ["apartment.scene_instance.json"]
    os.execv(cmd[0], cmd)
    return 0


if __name__ == "__main__":
    sys.exit(main())

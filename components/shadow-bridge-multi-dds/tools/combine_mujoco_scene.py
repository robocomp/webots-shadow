#!/usr/bin/env python3
"""Combine the Shadow model with the generated Webots collision-world XML."""

import argparse
import math
import re
from apartment import furnish
from pathlib import Path


def wall_faces(path):
    """Approximate each vertical OBJ panel with a 10 mm thick box in Z-up coordinates."""
    vertices = []
    seen = set()
    for line in path.read_text().splitlines():
        if line.startswith("v "):
            x, z, neg_y = map(float, line.split()[1:4])
            vertices.append((x, -neg_y, z))
        if not line.startswith("f "):
            continue
        face = [vertices[int(token.split("/")[0])-1] for token in line.split()[1:]]
        ends = sorted({(x,y) for x,y,z in face})
        heights = sorted({z for x,y,z in face})
        if len(ends) != 2 or len(heights) != 2:
            continue
        key = (*ends, *heights)
        if key in seen:
            continue
        seen.add(key)
        (x,y),(u,v) = ends
        a,b = heights
        angle = math.atan2(v-y, u-x)
        length = math.hypot(u-x, v-y)
        # Keep the exposed face at the WBT mesh beside DOOR_0. Centering
        # the added thickness on it obstructs the lever at full opening.
        if path.stem=="wall_west" and len(seen)==26:
            x-=.005*math.sin(angle)
            u-=.005*math.sin(angle)
            y+=.005*math.cos(angle)
            v+=.005*math.cos(angle)
        yield (f'    <geom name="{path.stem}_{len(seen)}" type="box" '
               f'pos="{(x+u)/2} {(y+v)/2} {(a+b)/2}" euler="0 0 {angle}" '
               f'size="{length/2} 0.005 {(b-a)/2}" rgba="0 0 0 0.01"/>')


def proto_walls(path):
    for i, block in enumerate(re.findall(r"(?m)^Wall\s*\{([^{}]*)", path.read_text())):
        def field(name, fallback):
            line = re.search(rf"(?m)^\s*{name}[ \t]+([^\n]+)", block)
            return list(map(float, line[1].split())) if line else fallback
        x,y,z = field("translation", [0,0,0])
        w,d,h = field("size", [1,0.2,2.4])
        rx,ry,rz,angle = field("rotation", [0,0,1,0])
        yield (f'    <geom name="proto_wall_{i}" type="box" material="wall_material" '
               f'pos="{x} {y} {z+h/2}" axisangle="{rx} {ry} {rz} {angle}" '
               f'size="{w/2} {d/2} {h/2}"/>')


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("robot", type=Path)
    parser.add_argument("environment", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()

    robot = args.robot.read_text()
    # Living-room center, retaining the robot's wheel clearance and heading.
    robot = robot.replace('<body name="shadow" pos="0 0 0.033">',
                          '<body name="shadow" pos="-2.1 4.65 0.033">', 1)
    robot = robot.replace('  <compiler ', '''  <statistic center="-3.4 6.8 0.55" extent="11"/>
  <visual>
    <headlight ambient=".38 .37 .37" diffuse=".14 .14 .14" specular="0 0 0"/>
    <map znear=".003"/>
  </visual>
  <compiler ''', 1)
    robot = re.sub(r'    <light name="room_.*', '', robot)
    lights = []
    world=args.environment.with_suffix(".wbt").read_text()
    from apartment import fmt
    for i,match in enumerate(re.finditer(r'PointLight\s*\{([^{}]+)\}',world)):
        def values(key):
            return list(map(float,re.search(rf'\b{key}\s+([^\n]+)',match[1])[1].split()))
        pos=values('location')
        if pos[2]<1:
            lamp=world[:match.start()].rsplit('DEF NIGHTLAMP_',1)[1]
            xyz=map(float,re.search(r'translation\s+([^\n]+)',lamp)[1].split())
            pos=[a+b for a,b in zip(pos,xyz)]
        # Fixed-function OpenGL has no Webots tone mapper. Preserve relative power.
        rgb=fmt([c*values('intensity')[0]*.15 for c in values('color')])
        lights.append(f'<light name="wbt_{i}" pos="{fmt(pos)}" dir="0 0 -1" cutoff="90" exponent="0" '
                      f'attenuation="{fmt(values("attenuation"))}" diffuse="{rgb}" specular=".03 .03 .03" castshadow="false"/>')
    details,env_body=furnish(world,args.robot.parent/"assets/apartment")
    for side in ("west", "east"):
        panels = list(wall_faces(args.robot.parent / "assets" / "scenario" / f"wall_{side}.obj"))
        print(side, len(panels), "wall panels")
        env_body += "\n" + "\n".join(panels)
    env_body += "\n" + "\n".join(proto_walls(args.environment.with_suffix(".wbt")))
    # These three jamb surfaces overlap the hinge axis in the WBT. Treat them
    # like the door frames (bit 4). Shadow and the scanners still see the walls.
    for jamb in ("wall_west_2","wall_west_3","proto_wall_7"):
        key=f'<geom name="{jamb}"'
        if env_body.count(key)!=1:
            raise ValueError(f"Check the hinge clearance at {jamb}")
        env_body=env_body.replace(key,key+' contype="4"')
    env_body += "\n" + "\n".join(lights)
    robot = robot.replace('meshdir="assets"', 'meshdir="../assets"', 1)
    visual_meshes = [
        ("floor_visual", "scenario/floor_threerooms.obj", "0 0 0", "1 1 1", "oak"),
        ("wall_west_visual", "scenario/wall_west.obj", "0 0 0", "1 1 1", "wall_material"),
        ("wall_east_visual", "scenario/wall_east.obj", "0 0 0", "1 1 1", "wall_material"),
        ("heater_visual_1", "scenario/heater.obj", "-6.77985 0.173777 0", "1.3333333 1 1", "metal_material"),
        ("heater_visual_2", "scenario/heater.obj", "-1.86985 0.173777 0", "1.3333333 1 1", "metal_material"),
        ("rodapies_visual", "scenario/rodapies.obj", "-0.01277 0.01388 0", "0.997 0.997 1", "trim_material"),
        ("blackboard_visual", "scenario/blackboard.obj", "-1.75132 -0.711225 0", "1 1 1", "black_material"),
        ("cable_tray_visual", "scenario/cable_tray.obj", "0 0 0", "1 1 1", "metal_material"),
    ]
    assets = "\n".join(
        f'    <mesh name="{name}" file="{file}" scale="{scale}"/>'
        for name, file, _, scale, _ in visual_meshes
    )
    materials = '''    <material name="floor_material" rgba="0.62 0.42 0.22 1"/>
    <material name="wall_material" rgba="0.92 0.90 0.84 1"/>
    <material name="metal_material" rgba="0.45 0.48 0.50 1"/>
    <material name="white_material" rgba="0.92 0.92 0.90 1"/>
    <material name="trim_material" rgba="0.80 0.72 0.60 1"/>
    <material name="black_material" rgba="0.08 0.10 0.12 1"/>
    <material name="counter_material" rgba="0.70 0.72 0.68 1"/>'''
    geoms = "\n".join(
        f'    <geom name="{name}" type="mesh" mesh="{name}" pos="{pos}" quat="0.70710678 0.70710678 0 0" material="{material}" contype="0" conaffinity="0"/>'
        for name, _, pos, _, material in visual_meshes
    )
    robot = robot.replace("  </asset>", materials + "\n" + details + "\n" + assets + "\n  </asset>", 1)
    robot = robot.replace('size="20 20 0.1" material="body_material"', 'size="20 20 0.1" rgba="0 0 0 0.001"')
    robot = robot.replace("  </worldbody>", env_body + "\n" + geoms + "\n  </worldbody>", 1)
    robot = robot.replace('model="robocomp-shadow"', 'model="threerooms-piso-living-shadow"', 1)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(robot)
    print(f"wrote {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

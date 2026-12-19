#!/usr/bin/env python3
"""Best-effort exporter for simple Webots Solid bounding boxes.

Webots PROTOs are not an interchange format and many objects in the piso world are remote
EXTERNPROTOs. This exporter therefore converts explicit Solid/boundingObject Box pairs and emits a
manifest of nodes that require a native MuJoCo replacement. It is intentionally conservative:
missing geometry is reported instead of being silently invented.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path


SOLID = re.compile(r"\bSolid\s*\{")
TRANSLATION = re.compile(r"\btranslation\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)")
NAME = re.compile(r"\bname\s+\"([^\"]+)\"")
BOX = re.compile(r"\bBox\s*\{[^}]*?\bsize\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)", re.S)


def blocks(text: str):
    for match in SOLID.finditer(text):
        depth = 0
        end = match.start()
        for i in range(match.end() - 1, len(text)):
            if text[i] == "{":
                depth += 1
            elif text[i] == "}":
                depth -= 1
                if depth == 0:
                    end = i + 1
                    break
        yield text[match.start():end]


def convert(source: Path, target: Path) -> int:
    text = source.read_text(encoding="utf-8", errors="replace")
    geoms = []
    missing = []
    for index, block in enumerate(blocks(text)):
        name_match = NAME.search(block)
        name = name_match.group(1) if name_match else f"solid_{index}"
        pose = TRANSLATION.search(block)
        box = BOX.search(block)
        if not pose or not box:
            missing.append(name)
            continue
        px, py, pz = pose.groups()
        sx, sy, sz = box.groups()
        geoms.append(f'    <geom name="{name}" type="box" pos="{px} {py} {pz}" size="{float(sx)/2} {float(sy)/2} {float(sz)/2}"/>')

    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open("w", encoding="utf-8") as out:
        out.write('<mujoco model="threerooms-piso-living-export">\n')
        out.write('  <!-- Generated from Webots boundingObject boxes. Review the manifest before use. -->\n')
        out.write('  <compiler coordinate="local" autolimits="true"/>\n')
        out.write('  <option gravity="0 0 -9.81"/>\n')
        out.write('  <worldbody>\n')
        out.write('    <geom name="floor" type="plane" size="30 30 0.1"/>\n')
        out.write("\n".join(geoms))
        out.write('\n  </worldbody>\n</mujoco>\n')

    manifest = target.with_suffix(".manifest.txt")
    manifest.write_text(
        f"source={source}\nconverted_box_geometries={len(geoms)}\n"
        f"unconverted_solids={len(missing)}\n" + "\n".join(missing) + "\n",
        encoding="utf-8",
    )
    print(f"wrote {target} ({len(geoms)} boxes)")
    print(f"wrote {manifest}; unresolved solids: {len(missing)}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("target", type=Path)
    args = parser.parse_args()
    return convert(args.source, args.target)


if __name__ == "__main__":
    raise SystemExit(main())

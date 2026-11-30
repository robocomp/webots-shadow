"""Draws the person's walking route between WAYPOINT_n poses.

Supervisor controller. It reads the route from the concept_person config (Person.Walk.Prefix/Start/Loop,
the same keys the agent walks) and keeps two IndexedLineSets in sync with the waypoint positions:
PATH_START (orange, walked once) and PATH_LOOP (cyan, walked in a loop). Moving a waypoint or editing
the config redraws the lines while the simulation runs.

controllerArgs: [<path to concept_person etc/config>]
"""
import os
import re
import sys

from controller import Supervisor

LINE_Z = 0.006        # just above the floor: the lidar and the camera hit the floor there anyway
UPDATE_MS = 500       # redraw period


def read_route(config_path):
    """Returns (start DEFs, loop DEFs) from the concept_person config, or None if unreadable."""
    try:
        with open(os.path.expandvars(config_path)) as f:
            text = f.read()
    except OSError:
        return None
    values = {}
    for key in ("Prefix", "Start", "Loop"):
        m = re.search(r'^\s*Person\.Walk\.' + key + r'\s*=\s*"?([^"\n]*)"?', text, re.M)
        values[key] = m.group(1).strip() if m else ""
    prefix = values["Prefix"] or "WAYPOINT_"
    split = lambda s: [prefix + t.strip() for t in s.split(",") if t.strip()]
    return split(values["Start"]), split(values["Loop"])


def update_mf(field, values, set_item, insert_item):
    """Overwrites an MF field in place: sets existing items, appends new ones, drops the extra tail."""
    for i, v in enumerate(values):
        if i < field.getCount():
            set_item(i, v)
        else:
            insert_item(i, v)
    while field.getCount() > len(values):
        field.removeMF(-1)


def set_lines(line_set, points, segments):
    """Rewrites an IndexedLineSet: points [(x, y)], segments [(i, j)] as index pairs.
    In place and ordered so no intermediate state indexes a missing point."""
    coord = line_set.getField("coord").getSFNode().getField("point")
    index = line_set.getField("coordIndex")
    point_values = [[x, y, LINE_Z] for x, y in points]
    index_values = [v for a, b in segments for v in (a, b, -1)]
    write_points = lambda: update_mf(coord, point_values, coord.setMFVec3f, coord.insertMFVec3f)
    write_index = lambda: update_mf(index, index_values, index.setMFInt32, index.insertMFInt32)
    if len(point_values) >= coord.getCount():
        write_points()
        write_index()
    else:
        write_index()
        write_points()


def main():
    robot = Supervisor()
    config_path = sys.argv[1] if len(sys.argv) > 1 else \
        "$ROBOCOMP/components/robocomp-insight/agents/concept_person/etc/config"
    start_set = robot.getFromDef("PATH_START")
    loop_set = robot.getFromDef("PATH_LOOP")
    if start_set is None or loop_set is None:
        print("[waypoint_path] PATH_START / PATH_LOOP nodes not found")
        return

    last = None
    warned = set()
    while robot.step(UPDATE_MS) != -1:
        route = read_route(config_path)
        if route is None:
            if "config" not in warned:
                print(f"[waypoint_path] cannot read {config_path}")
                warned.add("config")
            continue
        start, loop = route
        # Position of every DEF in the route; missing ones are skipped (warned once)
        positions = {}
        for name in dict.fromkeys(start + loop):
            node = robot.getFromDef(name)
            if node is None:
                if name not in warned:
                    print(f"[waypoint_path] no node with DEF {name}")
                    warned.add(name)
                continue
            x, y, _ = node.getField("translation").getSFVec3f()
            positions[name] = (round(x, 3), round(y, 3))
        state = (tuple(start), tuple(loop), tuple(sorted(positions.items())))
        if state == last:
            continue
        last = state

        names = list(positions)
        idx = {n: i for i, n in enumerate(names)}
        points = [positions[n] for n in names]
        # Start: its legs plus the step into the loop. Loop: its legs plus the closing leg.
        start_chain = [n for n in start + loop[:1] if n in idx]
        loop_chain = [n for n in loop + loop[:1] if n in idx]
        pairs = lambda chain: [(idx[a], idx[b]) for a, b in zip(chain, chain[1:]) if a != b]
        set_lines(start_set, points, pairs(start_chain))
        set_lines(loop_set, points, pairs(loop_chain))
        print(f"[waypoint_path] redrawn: {len(points)} waypoints, "
              f"{len(pairs(start_chain))} start + {len(pairs(loop_chain))} loop legs")


if __name__ == "__main__":
    main()

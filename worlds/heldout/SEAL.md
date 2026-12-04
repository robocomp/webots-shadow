# SEAL: heldout-1

- World commit: f8f8d49d32010163acc551c4998d5c5509b120d2 (branch heldout-world, webots-shadow)
- Date: 2026-12-04
- sha256 heldout-1.wbt: ad178a349f057ebb64a1fa9eff36f232852fdb4af9165cd8305b79a18dd21ac8
- sha256 heldout-1_gt.json: a0255008a2910f78d94f2af20dd0ef0f136ac013964337f774d622ade3a30636

## Blindness statement
While building this world I did not read the object agents' configuration or class files (*_concept/etc/config.toml, countable_concept, and the chair, table, refrigerator, hood, nightstand, bed and toilet agents' sources). I did not run any agent or tour, did not modify any existing world, and never opened Webots myself. I read only the base world threerooms-piso.wbt (conventions) and the grading scripts wbt_rooms.py, c3a_objects.py and furniture.py (to keep the file parseable). I ran those grading scripts read-only against the new world to check parsing. I did not look at or estimate how any agent would perform in it. Webots was opened only by the coordinator, who loaded the world once to check it opens (zero errors, zero warnings after two fixes to PROTO urls and bounding objects).

## Grader-compatibility findings (scripts unchanged)
1. wbt_rooms.py DOOR_WALL and SEEDS are base-world constants; rooms() fails unpatched. With DOOR_WALL = {"DOOR_0": ("x", 6.3), "DOOR_1": ("x", 6.3), "DOOR_2": ("y", -4.1)} and SEEDS = {"room_1": (-7.0, 5.0), "room_2": (-5.5, 8.5), "room_3": (-2.0, 5.0)} the polygons equal the GT (IoU 1.0). BOX already contains the world.
2. c3a_objects classifies tables by a name whitelist; TABLE_0, TABLE_1 and TABLE_3 carry the legacy names Table1, WoodenTable(1) and Table1(1) so they are graded.
3. c3a_objects compares with the node origin, not the footprint centre: offsets up to 0.31 m (worktops), 0.08 (toilet), 0.04 (fridge, REF_OFFSET unscaled). GT json has pose and origin_pose.
4. furniture.py fails on .obj bounding meshes (also on the base world) and ignores scale.

## Rule
After this seal nobody edits the world. Any later fix must be a new file (heldout-2) with the reason recorded.

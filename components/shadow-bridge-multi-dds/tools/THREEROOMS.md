# ThreeRooms tour checks

Run these commands from the shadow-bridge-multi-dds directory with the bridge running.
The client loads generated/DoorControl.ice using the Ice Python bindings.

```sh
python3 tools/door.py list
python3 tools/door.py close DOOR_0
python3 tools/door.py open DOOR_0
python3 tools/door.py open DOOR_1 --degrees 70
```

All three doors use a closed angle of zero. The client converts positive opening
degrees to negative radians. Direct Webots2Robocomp.setDoorAngle calls use
negative radians. The configured swing rate is 0.5 rad/s. Delivery records the
end of the commanded swing. Use camera or LiDAR feedback to verify clearance.
The standalone mujoco-simulate process has separate physics and cannot show
bridge commands. The bridge publishes its own views on DDS domain 7.

## Regression checks

Build scene_smoke, check_threerooms and apartment_view explicitly in the
MuJoCo build directory. Use the same library path as the bridge.

```sh
export LD_LIBRARY_PATH="$PWD/third_party/mujoco/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
scene=models/scenarios/threerooms-piso-living-mujoco.xml
bin/scene_smoke "$scene"
bin/apartment_view "$scene"
bin/check_threerooms
```

The first two commands use independent simulations. The viewer tool writes
apartment.ppm. The DDS check assumes a stationary Shadow at the configured
spawn. Test the live door commands only when the robot has cleared the swing
path. The reference WBT initial angles for DOOR_0, DOOR_1 and DOOR_2 are
-1.570913855, -1.217924605 and -1.570913855 radians respectively.

The smoke test checks 0–90 degree sweeps, hinge drift, accelerated scans
against MuJoCo, and base motion. It does not compare recorded Webots tours.
For cross-simulator testing use the same starting pose, door settings and
command sequence. The saved WBT robot pose differs from the bridge spawn
of (-2.10, 4.65) m with yaw 0.

## Regenerating the scene

The generated MJCF and assets run independently of Webots. Regeneration uses
the local worlds/piso assets, NumPy, Pillow and cached Webots PROTO files
indexed by SHA-1 of their source URLs. The input XML argument identifies its
sibling WBT. The exporter is specific to this apartment.

```sh
python3 tools/combine_mujoco_scene.py models/shadow.xml models/scenarios/threerooms-piso-living.xml models/scenarios/threerooms-piso-living-mujoco.xml
```

The renderer selects up to eight lights per camera rig. Power is scaled for
fixed-function OpenGL. Some fixtures, decorations, wall panels and collision
shapes remain simplified. Bpearl uses shared-memory DDS transport with
DataSharing disabled to avoid writer-history stalls observed during testing.

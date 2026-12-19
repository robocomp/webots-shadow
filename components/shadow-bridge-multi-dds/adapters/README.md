# ThreeRooms remote simulators

Run the commands below from `~/robocomp/components/webots-shadow/components/shadow-bridge-multi-dds`.
The host bridge owns the existing Ice endpoints and Fast DDS writers. Run only one normal bridge against those endpoints. The isolated checks open neither Ice nor DDS.

## Build and export

Use the RoboComp build environment of the original bridge. Qt 6, Embree 4 and Webots controller libraries are needed. Enable MuJoCo to retain all four selectors.

```bash
cmake -S . -B .runtime/build -DSHADOW_BRIDGE_WITH_MUJOCO=ON
cmake --build .runtime/build -j4 --target shadow_bridge_dds check_remote scene_smoke check_threerooms
python3 tools/export_remote_scene.py
```

The exporter uses Python 3, NumPy, Pillow and trimesh 4. It reads the assembled ThreeRooms MJCF and the Shadow graph from the sibling active_inference checkout. Use `--graph` to match a customized `MediaPlane.MountFile`. Re-export after changing the world or mount graph. The C++ backend checks the graph digest at startup and the adapter and bridge compare scene manifest digests.

## Habitat-Sim

This workstation has a local Habitat installation. To reproduce it with micromamba:

```bash
micromamba create -y -p "$PWD/.runtime/habitat" -c aihabitat -c conda-forge python=3.9 habitat-sim=0.3.3 headless withbullet 'numpy<2'
tools/start_bridge.py --simulator habitat --check
```

For normal use, run `tools/start_bridge.py --simulator habitat`. It starts the adapter, waits for its socket, then starts the bridge with a temporary copy of etc/config.toml. The same launcher accepts `webots` and `mujoco`. Their normal simulator prerequisites apply. The selected engine never overwrites the saved configuration.

To inspect the exported apartment interactively in the native `habitat-viewer` (which otherwise spawns at `(0, 0, 0)` on the south-east exterior corner wall without the separate door GLBs or room lighting):

```bash
python3 tools/view_habitat.py
```

This builds a derived spawn-centered bundle in `.runtime/scene/viewer` with the three doors at their pivots (`COM: [0, 0, 0]`), balanced room lighting, and a navmesh, leaving `.runtime/scene/apartment.stage_config.json` unchanged for `habitat_adapter.py`. Pass `--unlit` for flat plaster colors.

Optional container path on a host with Docker GPU support:

```bash
docker build -t shadow-habitat:0.3.3 -f adapters/Habitat.Dockerfile adapters
adapters/run_docker.sh habitat
# In another terminal
tools/start_bridge.py --simulator habitat --external --check
```

Omit `--check` to launch the normal bridge against that container.

## Isaac Sim 5.1 preview

The USD export and panorama lookup have been checked independently. The Isaac runtime and both GPU containers still need validation on an NVIDIA Container Toolkit host. Check the [NVIDIA setup and license instructions](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_container.html). The script requires the operator to have accepted the license and set `ACCEPT_EULA=Y`. It does not opt into telemetry. Check available disk space before pulling the image.

```bash
python3 -m pip install --target .runtime/export usd-core
PYTHONPATH=.runtime/export python3 tools/export_remote_scene.py --usd
adapters/run_docker.sh isaac
# After READY, in another terminal
tools/start_bridge.py --simulator isaac --check
```

Use `tools/start_bridge.py --simulator isaac` for the live bridge after the check passes. The host mounts the render assets and adapter code read-only and shares a socket directory. Docker networking and host IPC namespace sharing are unnecessary.

## Comparison limits

* These are camera and navigation test backends. Both use a shared planar kinematic Shadow, wheel radius, track and clearance from the robot model, circular-footprint collision checks against static projected bounds and door slabs, and a derived planar IMU. They do not model wheel slip, contact forces, tipping or a rendered Shadow chassis. Use Webots or MuJoCo for wheel dynamics.
* The camera mounts and registered depth profile are taken from shadow.json. The tested profile is 1280×720 ZED with square pixels and a 1920×960 panorama, aligned mounts, forward +Y, right +X, up +Z. Habitat uses a Y-up GLB and an equirectangular sensor. Isaac uses a Z-up USD stage, one RGB-D camera and six views for the panorama.
* Both remote backends trace LiDAR against the exported collision triangles with Embree on the host. Door meshes have separate local ray scenes. This provides a common geometric reference. Isaac RTX LiDAR and native Bullet or PhysX vehicle dynamics are future work.
* The private Linux SOCK_SEQPACKET protocol carries commands, pose, velocity, IMU and door state. Protocol v1 transfers one shared frame descriptor using SCM_RIGHTS. Its fixed RGB8, little-endian float32 metric depth and RGB8 panorama planes occupy 11,980,800 bytes. The adapter writes only on a synchronous capture request. A slow renderer can slow the simulation clock. The server serves one client at a time.
* A normal bridge restart resets pose and door angles. Run the separate DDS check with `bin/check_threerooms` at the default spawn. The offline checks do not claim a completed tour or validate agent reception.

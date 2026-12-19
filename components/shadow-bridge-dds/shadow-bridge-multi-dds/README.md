# Shadow multi-simulator bridge

This is a separate working copy of `shadow-bridge-dds`. The original Webots component is not
modified. The public RoboComp and DDS contracts remain the same; simulator-specific code is being
moved behind `SimulatorBackend`.

The backend boundary is intentionally future-proof: `webots`, `mujoco`, and a later `isaac`
implementation are selected by backend name, while the worker, RoboComp servants, DDS topics and
media descriptors remain shared. An ISAAC backend should implement `SimulatorBackend` and register
it in `src/simulator_backend.cpp`; it must not add another RoboComp server.

## MuJoCo Shadow model

`models/shadow.xml` is the first MuJoCo representation of the Webots Shadow robot. It preserves the
important physical contract from `protos/Shadow.proto`: 50 kg chassis, 100 mm drive wheels, 518 mm
wheel track, two free caster balls, and the same sensor names and mounts (`zed`, `zed-ranger`,
`helios`, `bpearl`, `camera_360_1`, `camera_360_2`, `accelerometer`, and `gyro`). The body mesh is
copied into `models/assets/shadow.stl` so the new component does not depend on the Webots tree.

The model is deliberately data-compatible rather than visually identical at this stage. MuJoCo
does not have Webots `DEF` nodes or native cylindrical LiDAR devices, so cameras and LiDARs are
represented by named sites and are rendered/ray-cast by `MujocoBackend`.

## Build

The existing Webots path remains available:

```bash
cmake -B build
cmake --build build -j12
```

With MuJoCo installed as a CMake package:

```bash
cmake -B build-mujoco -DSHADOW_BRIDGE_WITH_MUJOCO=ON
cmake --build build-mujoco -j12
```

This working copy also contains the Ubuntu MuJoCo 2.2.2 development files under
`third_party/mujoco`, extracted locally so root privileges are not required. The CMake file uses
that prefix automatically when `SHADOW_BRIDGE_WITH_MUJOCO=ON`; the build also embeds the local
runtime path. For manually running a MuJoCo utility, use:

```bash
export LD_LIBRARY_PATH="$PWD/third_party/mujoco/usr/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
```

Example configuration:

```toml
[Simulator]
Backend = "mujoco"

[MuJoCo]
Model = "models/shadow.xml"
LeftWheelActuator = "wheel_left"
RightWheelActuator = "wheel_right"
```

The next integration step is to make `SpecificWorker` consume `SimulatorBackend` frames and make
`MediaPlane` consume neutral `ImageFrame`/`LidarScan` values. That preserves the existing DDS topics
and generated RoboComp servants while removing Webots types from the common path.

## Scenario conversion

The current source scenario is copied to
`models/scenarios/threerooms-piso-living.wbt`. Webots worlds contain PROTOs and remote assets, so
there is no lossless text-only `.wbt` to MuJoCo conversion. The included exporter converts explicit
`Solid`/`boundingObject` boxes and writes a manifest of unresolved objects:

```bash
python3 tools/export_webots_world.py \
  models/scenarios/threerooms-piso-living.wbt \
  models/scenarios/threerooms-piso-living.xml
```

The generated XML is a collision-world starting point, not yet a visual-identical replacement.
Walls, doors, furniture and imported meshes listed in the manifest must be mapped to MuJoCo mesh or
primitive assets. The Shadow robot itself is already supplied by `models/shadow.xml`; it should be
included as the controlled body when the exported scenario is combined.

## Webots/MuJoCo parity test

Both simulators should execute the same command trace in the copied three-room scenario. The backend
test harness should emit JSON-lines containing the common values, for example:

```json
{"t": 1.0, "pose": [0.2, 0.1, 0.0], "odom": [0.4, 0.0, 0.1], "imu": [0.0, 0.0, 9.81]}
```

Compare the two traces with:

```bash
python3 tools/compare_traces.py webots.jsonl mujoco.jsonl --atol 0.03
```

The comparison is intentionally at the simulator-neutral boundary. It checks timestamps, pose,
odometry, IMU and LiDAR fields while leaving rendering implementation details inside each backend.
The final acceptance test should additionally discover the same DDS descriptors and consume both
runs through the unchanged RoboComp clients.

---
This project aims to build middleware that facilitates communication and integration between the Webots robotics simulator and the Robocomp framework.

## Webots Robot Configuration
For the component to effectively communicate with the robot in Webots, it's essential to configure the robot's controller to `<extern>` in your Webots scene. This ensures that the robot's behavior is externally controlled by a program outside Webots, in this case, our middleware.

### Steps to Configure Robot in Webots
**Open your Webots world file:** This is typically a .wbt file where your robot and environment are defined.

**Select your robot node:** In the scene tree (usually on the left side of the Webots interface), find and select your robot node.

**Modify the controller field:** In the robot's properties (usually on the right side of the Webots interface), find the `controller` field. Change its value to `<extern>`.

**Save the world file:** Ensure you save the .wbt file after making this change.

Now, when you run the simulation in Webots, the robot will wait for an external controller (**Webots2Robocomp** in this case) to connect and take control.

## Interfaces & Units

A full description of every interface this component offers (implemented and published), including the units of each field, is available in **[INTERFACES.md](INTERFACES.md)**.

## Connecting Middleware to Webots
Once the robot's controller is set to `<extern>`, ensure your middleware is ready to connect. Typically, you'd do this:

    · Start Webots and play the simulation.
    · Launch the middleware. It should automatically detect the robot waiting for an external controller and establish a connection.


## Configuration parameters
Like any other component, Webots2Robocomp requires a configuration file to start. In etc/config or etc/config.toml, you can find an example of the configuration file.

## Starting the component
To avoid modifying the config file directly in the repository, you can copy it to the component's home directory. This prevents changes from being overridden by future `git pull` commands:

```bash
cd <Webots2Robocomp's path> 
cp etc/config etc/yourConfig
```

After editing the new config file we can run the component:

```bash
cmake -B build && make -C build -j12 # Compile the component
bin/Webots2Robocomp etc/yourConfig # Execute the component
```
-----
-----
# Developer Notes
This section explains how to work with the generated code of Webots2Robocomp, including what can be modified and how to use key features.
## Editable Files
You can freely edit the following files:
- etc/* – Configuration files
- src/* – Component logic and implementation
- README.md – Documentation

The `generated` folder contains autogenerated files. **Do not edit these files directly**, as they will be overwritten every time the component is regenerated with RoboComp.

## ConfigLoader
The `ConfigLoader` simplifies fetching configuration parameters. Use the `get<>()` method to retrieve parameters from the configuration file.
```C++
// Syntax
type variable = this->configLoader.get<type>("ParameterName");

// Example
int computePeriod = this->configLoader.get<int>("Period.Compute");
```

## StateMachine
RoboComp components utilize a state machine to manage the main execution flow. The default states are:

1. **Initialize**:
    - Executes once after the constructor.
    - May use for parameter initialization, opening devices, and calculating constants.
2. **Compute**:
    - Executes cyclically after Initialize.
    - Place your functional logic here. If an emergency is detected, call goToEmergency() to transition to the Emergency state.
3. **Emergency**:
    - Executes cyclically during emergencies.
    - Once resolved, call goToRestore() to transition to the Restore state.
4. **Restore**:
    - Executes once to restore the component after an emergency.
    - Transitions automatically back to the Compute state.

### Setting and Getting State Periods
You can get the period of some state with de function `getPeriod` and set with `setPeriod`
```C++
int currentPeriod = getPeriod("Compute");   // Get the current Compute period
setPeriod("Compute", currentPeriod * 0.5); // Set Compute period to half
```

### Creating Custom States
To add a custom state, follow these steps in the constructor:
1. **Define Your State** Use `GRAFCETStep` to create your state. If any function is not required, use `nullptr`.

```C++
states["CustomState"] = std::make_unique<GRAFCETStep>("CustomState", period, 
                                                      std::bind(&SpecificWorker::customLoop, this),  // Cyclic function
                                                      std::bind(&SpecificWorker::customEnter, this), // On-enter function
                                                      std::bind(&SpecificWorker::customExit, this)); // On-exit function

```
2. **Define Transitions** Add transitions between states using `addTransition`. You can trigger transitions using Qt signals such as `entered()` and `exited()` or custom signals in .h.
```C++
// Syntax
states[srcState]->addTransition(originOfSignal, signal, dstState)

// Example
states["CustomState"]->addTransition(states["CustomState"].get(), SIGNAL(entered()), states["OtherState"].get());
states["Compute"]->addTransition(this, SIGNAL(customSignal()), states["CustomState"].get());

```
3. **Add State to the StateMachine** Include your state in the state machine:
```C++
statemachine.addState(states["CustomState"].get());

```

## Hibernation Flag
The `#define HIBERNATION_ENABLED` flag in `specificworker.h` activates hibernation mode. When enabled, the component reduces its state execution frequency to 500ms if no method calls are received within 5 seconds. Once a method call is received, the period is restored to its original value.

Default hibernation monitoring runs every 500ms.

## Changes Introduced in the New Code Generator
If you’re regenerating or adapting old components, here’s what has changed:

- Deprecated classes removed: `CommonBehavior`, `InnerModel`, `AGM`, `Monitors`, and `src/config.h`.
- Configuration parsing replaced with the new `ConfigLoader`, supporting both .`toml` and legacy configuration formats.
- Skeleton code split: `generated` (non-editable) and `src` (editable).
- Component period is now configurable in the configuration file.
- State machine integrated with predefined states: `Initialize`, `Compute`, `Emergency`, and `Restore`.
- With the `dsr` option, you generate `G` in the GenericWorker, making the viewer independent. If you want to use the `dsrviewer`, you will need the `Qt GUI (QMainWindow)` and the `dsr` option enabled in the **CDSL**.
- Strings in the legacy config now need to be enclosed in quotes (`""`).

## Adapting Old Components
To adapt older components to the new structure:

1. **Add** `Period.Compute` and `Period.Emergency` and swap Endpoints and Proxies with their names in the `etc/config` file.
2. **Merge** the new `src/CMakeLists.txt` and the old `CMakeListsSpecific` files.
3. **Modify** `specificworker.h`:
    - Add the `HIBERNATION_ENABLED` flag.
    - Update the constructor signature.
    - Replace `setParams` with state definitions (`Initialize`, `Compute`, etc.).
4. **Modify** `specificworker.cpp`:
    - Refactor the constructor entirely.
    - Move `setParams` logic to the `initialize` state using `ConfigLoader.get<>()`.
    - Remove the old timer and period logic and replace it with `getPeriod()` and `setPeriod()`.
    - Add the new function state `Emergency`, and `Restore`.
    - Add the following code to the implements and publish functions:
        ```C++
        #ifdef HIBERNATION_ENABLED
            hibernation = true;
        #endif
        ```
5. **Update Configuration Strings**, ensure all strings in the `config` under legacy are enclosed in quotes (`""`), as required by the new structure.
6. **Using DSR**, if you use the DSR option, note that `G` is generated in `GenericWorker`, making the viewer independent. However, to use the `dsrviewer`, you must integrate a `Qt GUI (QMainWindow)` and enable the `dsr` option in the **CDSL**.
7. **Installing toml++**, to use the new .toml configuration format, install the toml++ library:
```bash
mkdir ~/software 2> /dev/null; git clone https://github.com/marzer/tomlplusplus.git ~/software/tomlplusplus
cd ~/software/tomlplusplus && cmake -B build && sudo make install -C build -j12 && cd -
```
8. **Installing qt6 Dependencies**
```bash
sudo apt install qt6-base-dev qt6-declarative-dev qt6-scxml-dev libqt6statemachineqml6 libqt6statemachine6

mkdir ~/software 2> /dev/null; git clone https://github.com/GillesDebunne/libQGLViewer.git ~/software/libQGLViewer
cd ~/software/libQGLViewer && qmake6 *.pro && make -j12 && sudo make install && sudo ldconfig && cd -
```
9. **Generated Code**, When the component is generated, a `generated` folder is created containing non-editable files. You can delete everything in the `src` directory except for:
- `src/specificworker.h`
- `src/specificworker.cpp`
- `src/CMakeLists.txt`
- `src/mainUI.ui`
- `README.md`
- `etc/config`
- `etc/config.toml`
- Your Clases...

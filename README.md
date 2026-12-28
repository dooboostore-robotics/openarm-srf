English · [한국어](README_KO.md)

# openarm-srf

**The two arms of OpenArm in [srf](https://github.com/dooboostore-robotics/srf).** One device for both arms and their grippers, one E-STOP that stops all of it. Only the simulated arms exist so far. The real ones (CAN) are not here yet.

![Web viewer: the way of the right hand to where it was dragged, before the arm goes](docs/images/openarm.png)

*The web viewer of tests/openarm. The arms are in the physics of srf-simulator.*

## What is inside

| Layer | Class | What it does |
|---|---|---|
| Node | `openarm_srf::OpenArmNode` | **The one thing to create.** Starts the device, registers it with [srf-control](https://github.com/dooboostore-robotics/srf-control), publishes `diagnostics` |
| Control | `openarm_srf::OpenArmControl` | State `position`, `velocity`, `effort` and command `position` of each joint |
| Device | `openarm_srf::OpenArmDevice` | What every target passes before it reaches a motor: E-STOP, limits, speed |
| Simulator | `openarm_srf::simulator::SimulatedOpenArm` | The same device, plugged into a robot of [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) |

The code does not ask for the version of the OpenArm. Joint names, limits and the kind of finger come from the URDF (`openarm_joints(urdf)`): `openarm_[right_|left_]joint1` … `joint7`, `finger_joint1`. v1.0 and v2.0 are two robot descriptions. v1.0 is the one that was run.

```cpp
openarm_srf::simulator::SimulatedOpenArm device(openarm_srf::openarm_joints(urdf));
simulator.add_plugin(device, simulator.add_robot(body, app));

srf_control::ControlManager controls(app.context());
openarm_srf::OpenArmNode arms(app.context(), controls, device);  // controls outlives the node
controls.start();
```

An app with controllers: [srf-examples/tests/openarm](https://github.com/dooboostore-robotics/srf-examples/tree/main/tests/openarm).

## E-STOP

| Level | Arms | Grippers | After the reset |
|---|---|---|---|
| `EStop::ReleaseTorque` (0) | **fall** | let go | the torque comes back where they fell |
| `EStop::HoldTorque` (1) | stand still | keep their grip | as they are |

After the reset only a new target moves them. More: [architecture](docs/architecture.md).

## Build and test

CMake 3.25, a C++20 compiler, git, zlib, zstd, libsodium. srf-engine and srf-control are taken from the folder next to this one, or from GitHub when they are not there.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
ctest --test-dir build --output-on-failure   # needs no arm
```

The simulator is added by the CMake of the app, after srf-simulator: `add_subdirectory(<openarm-srf>/simulator …)`, target `openarm_srf::simulator`.

## Not here yet

- The real arms (CAN). The meshes and the URDF of the OpenArm are not here either: they are read from [openarm_description](https://github.com/enactic/openarm_description).
- Gravity compensation. The arms stand a few degrees under their target because of their weight.
- Collision checks.

MIT License. OpenArm is by Enactic, Inc. This repository is not affiliated with them.

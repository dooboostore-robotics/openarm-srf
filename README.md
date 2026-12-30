English · [한국어](README_KO.md)

# openarm-srf

**The two arms of OpenArm in [srf](https://github.com/dooboostore-robotics/srf).** One device for both arms and their grippers, one E-STOP that stops all of it. There are two of them: the simulated arms, and the real ones over CAN. **The real ones have never been run on an arm yet**, only against motors that are made up in the tests.

![Web viewer: the way of the right hand to where it was dragged, before the arm goes](docs/images/openarm.png)

*The web viewer of examples/openarm. The arms are in the physics of srf-simulator.*

## What is inside

| Layer | Class | What it does |
|---|---|---|
| Node | `openarm_srf::OpenArmNode` | **The one thing to create.** Registers the device with `context.devices()`, publishes `diagnostics`, and gives the arms the [states of a ROS 2 driver](#states) |
| Control | `openarm_srf::OpenArmControl` | State `position`, `velocity`, `effort` and command `position` of each joint |
| Device | `openarm_srf::OpenArmBaseHardware` | What every target passes before it reaches a motor: E-STOP, limits, speed, and a check of your own (`set_guard`) |
| Real arms | `openarm_srf::OpenArmHardware` | The same device on CAN, one interface for each arm. Linux only, target `openarm_srf::hardware` |
| Check | `openarm_srf::check_trajectory` | Looks at a whole trajectory before it goes: joints, numbers, limits, start, speed. Not collisions |
| Both arms of an app | `openarm_srf::ArmsConfig`, `ArmCheck`, `ArmWalk`, `ArmGoals` | Target `openarm_srf::arms`, there when the build has srf-manipulation: `arms.yaml`, whether a way touches the other arm or the body, the goals to a controller one after the other |
| Simulator | `openarm_srf::simulator::SimulatedOpenArmHardware` | The same device, plugged into a robot of [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) |

The code does not ask for the version of the OpenArm. Joint names, limits and the kind of finger come from the URDF (`openarm_joints(urdf)`): `openarm_[right_|left_]joint1` … `joint7`, `finger_joint1`. v1.0 and v2.0 are two robot descriptions. v1.0 is the one that was run.

```cpp
openarm_srf::simulator::SimulatedOpenArmHardware device(openarm_srf::openarm_joints(urdf));
simulator.add_plugin(device, simulator.add_robot(body, app));

openarm_srf::OpenArmNode arms(app.context(), device);
app.context().devices().start();
```

An app with controllers: [srf-examples/examples/openarm](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/openarm).

## States

`OpenArmNode` is a [`LifecycleNode`](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/lifecycle.md), as the driver of a ROS 2 robot.

| Transition | The arms |
|---|---|
| `configure` | The device is opened and the joints are read. No motor is told anything |
| `activate` | They get their torque at the pose they have. Refused, with the reason, while a joint is silent or far outside its limits, while the E-STOP is on, or with `torque = false` |
| `deactivate` | **They fall**, the grippers let go. The joints are still read |
| `cleanup` | The device is closed |

**The torque of one joint**: `set_torque(joint, false)`, or the service `<joint>/set_torque` (`std_srvs/SetBool`). While the node is active only that joint **falls**, the others hold. With a guard (`set_guard`) that watches for collisions, a joint that falls close to the body makes both arms stop (E-STOP level 1). It stays off through an E-STOP and its reset, and gets its torque at the place where it is when it is switched on again or at the next `activate`. `diagnostics` has for each joint `<joint>/torque` (`on`, `off`) and `<joint>/error` (no answer, the fault of its motor).

The node goes to active by itself. For real arms create it with `{{"autostart_node", false}}`, call `configure()`, and let a person activate it (`openarm/change_state`). A cable that is out changes no state: a bus that is gone for a moment must not drop the arms. A node that was active once goes on telling the motors to stay off until its program ends.

## The real arms

```cpp
openarm_srf::OpenArmHardware device(openarm_srf::openarm_joints(urdf), {.right = "can0", .left = "can1"});  // the rest as above
```

`CanOptions`: the two interfaces, `fd` (CAN FD, on), `torque` (`false`: no motor is switched on or told a target, `activate` is refused), and the gains, by default the ones of the maker's driver. The interfaces have to be up. When one is down, `trouble()` and `diagnostics` give the command.

- After `activate` the next cycle of the control loop switches the motors on, at the pose they have. No joint sets off by itself, but an arm that is held up sinks a few degrees under its weight.
- **`stop()` and `disconnect()` let the torque go: the arms fall.** `trouble()` then names the motors that did not say that they let go.
- **A process that is killed (`kill -9`) leaves the motors holding their last target.** Hold the arms and switch their power off. The next program does not let them go by itself: `trouble()` names the motors that are still on, and `ReleaseTorque` lets them go.
- **A motor that went off gets its torque again by itself** when it answers again, at the place it has then. Not while `ReleaseTorque` is on or the node is not active.
- When a joint comes in more than 0.2 rad (a sliding finger 10 mm) outside its limits, no joint that comes in gets torque: its zero is wrong, or the two arms are swapped. Two swapped arms that both hang down are not noticed.

## E-STOP

| Level | Arms | Grippers | After the reset |
|---|---|---|---|
| `EStop::ReleaseTorque` (0) | **fall** | let go | the torque comes back where they fell, if the node is active |
| `EStop::HoldTorque` (1) | stand still | keep their grip | as they are |

After the reset only a new target moves them. The device presses level 1 itself when its guard gives a reason; `stopped_by()` tells it. More: [architecture](docs/architecture.md).

## Build and test

CMake 3.25, a C++20 compiler, git, zlib, zstd, libsodium. srf-engine is taken from the folder next to this one, or from GitHub when it is not there.

On Linux the first configure also fetches [openarm_can](https://github.com/enactic/openarm_can) 1.4.1 of the maker (Apache-2.0). Two of its source files, which pack the motor messages, are compiled into `openarm_srf::hardware`; nothing of it is copied into this repository. Without the real arms: `-DOPENARM_SRF_BUILD_DEVICE=OFF`. With a checkout of your own: `-DFETCHCONTENT_SOURCE_DIR_OPENARM_CAN=<dir>`.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
ctest --test-dir build --output-on-failure   # needs no arm
```

The simulator is added by the CMake of the app, after srf-simulator: `add_subdirectory(<openarm-srf>/simulator …)`, target `openarm_srf::simulator`.

## Viewer plugins

The arms in the viewers of [srf-viz](https://github.com/dooboostore-robotics/srf-viz): each joint with its load, fault and torque, moving them by sliders, dragging the hand in 3D with a preview of the planned way, home pose, stop. `add_subdirectory(<openarm-srf>/viz …)` after srf-viz, srf-manipulation and openarm-srf.

| Viewer | Target | In the `main` |
|---|---|---|
| Web | `openarm_srf::viz_web` | `openarm_srf::viz::register_web_plugin(registry, teleop)` with an `ArmTeleop` |
| Qt | `openarm_srf::viz_qt` | `OpenArmQtPlugin(model, arms, screen)` with an `ArmsModel` |
| Terminal | `openarm_srf::viz_tui` | `OpenArmTuiPlugin(arms, check)` |

- `viz/core/` is what the three share: `ArmTeleop` (the commands to the arms), `ArmMover` (the rules of sliders, home pose and stop), `ArmsModel` (what is shown). Each open web page has its own `viz/web/arm_page` in the viewer and calls it every 0.1 s while it moves the arms. The page is `viz/web/front/` → `artifacts/viz/web/openarm_srf.js`.
- The App of the viewer needs `executor_threads` > 0 and `ArmTeleop::remappings(arms)`.
- A node of the app that moves the arms by itself is given as `also_stop`, so that **stop** switches it off too. examples/openarm does it with its phones.

## Not here yet

- A run on real arms.
- The meshes and the URDF of the OpenArm: they are read from [openarm_description](https://github.com/enactic/openarm_description).
- Gravity compensation. The arms stand a few degrees under their target because of their weight.
- Collision checks by itself. The app puts `ArmCheck::guard` in with `set_guard`, as examples/openarm does.

MIT License. OpenArm is by Enactic, Inc. This repository is not affiliated with them.

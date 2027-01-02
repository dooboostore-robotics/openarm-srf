# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Web: `openarm/stop` does not wait for what the page sent before it, and what of that is not done yet is refused (needs the srf-viz with `add_stop_service`).
- `viz/`: the screens of the arms for the web, Qt and terminal viewers (targets `openarm_srf::viz_web`, `viz_qt`, `viz_tui`), and `openarm_srf::arms`: `ArmsConfig`, `ArmCheck`, `ArmWalk`, `ArmGoals`. They were in srf-examples/tests/openarm.
- `OpenArmBaseHardware`: both arms and grippers as one `srf_engine::hardware::Hardware` with the two E-STOP levels, limits from the URDF and a speed limit.
- `OpenArmControl` and `OpenArmNode`: the arms in srf-control, with `diagnostics`.
- `simulator/`: `SimulatedOpenArmHardware`, the same device in the physics of srf-simulator.
- `OpenArmHardware` (target `openarm_srf::hardware`, Linux, CMake option `OPENARM_SRF_BUILD_HARDWARE`): the real arms over CAN. Not run on real arms yet, only against made-up motors in the tests. The packing of the motor messages is compiled from the maker's openarm_can 1.4.1 (Apache-2.0), fetched at configure time.
- `check_trajectory`: looks at a trajectory before it goes, for `refusal()` of `srf_control::JointTrajectoryController`. Not collisions.
- `OpenArmBaseHardware::held`: what the motors are told, for a controller that must hold the arms where they are.
- `OpenArmBaseHardware::set_guard` and `stopped_by`: a check of the app in every cycle. When it gives a reason, the device presses its own E-STOP with `HoldTorque`.
- `OpenArmBaseHardware::trouble`: what is wrong with the link, a motor or a joint, also in `diagnostics`.

### Changed

- **Breaking**: the headers are in the folders that all drivers have: `openarm_base_hardware.hpp`, `openarm_hardware.hpp` are in `openarm_srf/hardware/`, `openarm_control.hpp` is in `openarm_srf/devices/control/`. The stand-in of the simulator is in `openarm_srf/simulator/hardware/`. Classes are unchanged.
- The texts of the viewer plugins are in `configs/lang/` (were in `artifacts/lang/`). A plugin gives the folder to the viewer (`add_lang` of srf-viz), so they are read at start and not built in.
- Terminal: the tab subscribes through `TopicService` (needs the srf-viz with `core/services/`).
- Web: the panel and the tab are classes, one a file, given as `export default` (`SrfViz.PluginDefinition` of srf-viz). The elements are `<openarm-srf-arms>`, `<openarm-srf-joint>` and `<openarm-srf-plan>` (were `<openarm-…>`). They look, move and stop as before, but a handle or a finger that is still held when the tab is left is let go and sends nothing.
- **Breaking**: `mover` is not exported by `openarm_srf.js` any more: `host.plugin('openarm')?.api` is an `OpenArmApi`, `{ mover }`.
- `check_trajectory` lets `header.stamp` through (it had to be 0): `srf_control::JointTrajectoryController` begins at that time. Needs the srf-control that reads it.
- **Breaking**: `OpenArmNode` is a `srf_engine::LifecycleNode`, as a ROS 2 driver: `configure` reads the joints, `activate` gives the torque, `deactivate` takes it (the arms fall), `cleanup` closes the device. By default it goes to active by itself.
- **Breaking**: `OpenArmBaseHardware` begins without torque. `activate()` gives it or says why not, `deactivate()` takes it, `is_active()`. Without `OpenArmNode` an app has to call `activate()`.
- **Breaking**: `OpenArmNode` takes no `ControlManager`: it registers the arms with `context.devices()`. The library needs only srf-engine.
- While a joint that comes in is more than 0.2 rad (a sliding finger 10 mm) outside its limits, no joint that comes in gets its torque.
- A joint that is more than 0.2 rad from its last target when its motor answers again stays there until a new target. It went back before.

### Fixed

- Web, Qt: a handle that is held while the window or the tab is left sends nothing when the hand opens: no way is planned, and the gripper does not go.
- Web, Qt: a drag whose release never came is given up by the next press and sends nothing with its release. Esc during a drag ends the drag only (in Qt it closed the window).

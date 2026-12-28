# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `OpenArmDevice`: both arms and grippers as one `srf_engine::hardware::Hardware` with the two E-STOP levels, limits from the URDF and a speed limit.
- `OpenArmControl` and `OpenArmNode`: the arms in srf-control, with `diagnostics`.
- `simulator/`: `SimulatedOpenArm`, the same device in the physics of srf-simulator.

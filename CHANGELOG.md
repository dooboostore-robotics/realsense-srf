# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Changed

- The node headers end in `_node` like their classes: `realsense_srf/nodes/realsense.hpp` → `realsense_node.hpp`, `nodes/depth_processor.hpp` → `depth_processor_node.hpp` (`RealSenseNode`, `DepthProcessorNode` unchanged).
- Follows the renamed engine and viewer libraries: `srf_engine::` / `srf_engine::srf_engine`, viewer plugins on `srf_viz::qt`, `srf_viz::tui` and `srf_viz::web` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.

### Added

- One-step build: when srf-engine is not next to the repo, CMake fetches it from GitHub (`SRF_ENGINE_GIT_TAG`, default `main`); README "Quick start" and FetchContent usage.
- Depth processing: `realsense_srf::DepthProcessorNode` and the pure functions behind it (`depth_processing.hpp`: `process_depth`, `fit_floor`, `fill_depth_gaps`) — mask the robot's own pixels, range limit, floor-plane fit that corrects the camera pose, body box, gap filling and color alignment, each step a runtime parameter; publishes `…/process`, `…/process/pose`, the corrected camera TF and a diagnostics status. The web RealSense panel gets a toggle per step.
- Viewer plugins for srf-viz (`viz/`): Qt `realsense_srf::viz_qt`, terminal `realsense_srf::viz_tui` and web `realsense_srf::viz_web` (`plugins/realsense.js`) — the driver's diagnostics status at a glance; built only where the srf-viz targets exist.
- `realsense_srf::RealSenseNode`: one node that starts the camera and registers its sensor with `context.sensors()`, configured through srf parameters.
- Device: `RealSenseDevice` (color + depth through librealsense2, decimation and JPEG encoding on a worker thread) behind the `RealSenseCamera` interface, so a simulator stand-in can be plugged in; built only when librealsense2 is found.
- `RealSenseSensor`: publishes color and depth `srf::msgs::Image` topics and a `DiagnosticArray` once a second.
- Frame helpers: JPEG encoding (libjpeg), nearest-neighbour decimation, depth-to-color alignment and the D435 stereo shadow model.
- Tests (`realsense_srf_tests`): depth-to-color alignment.

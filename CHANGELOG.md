# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Viewer plugins for srf-viz (`viz/`): Qt `realsense_srf::viz_qt`, terminal `realsense_srf::viz_tui` and web `realsense_srf::viz_web` (`plugins/realsense.js`) — the driver's diagnostics status at a glance; built only where the srf-viz targets exist.
- `realsense_srf::RealSenseNode`: one node that starts the camera and registers its sensor with `context.sensors()`, configured through srf parameters.
- Device: `RealSenseDevice` (color + depth through librealsense2, decimation and JPEG encoding on a worker thread) behind the `RealSenseCamera` interface, so a simulator stand-in can be plugged in; built only when librealsense2 is found.
- `RealSenseSensor`: publishes color and depth `srf::msgs::Image` topics and a `DiagnosticArray` once a second.
- Frame helpers: JPEG encoding (libjpeg), nearest-neighbour decimation, depth-to-color alignment and the D435 stereo shadow model.
- Tests (`realsense_srf_tests`): depth-to-color alignment.

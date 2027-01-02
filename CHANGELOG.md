# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Qt: the tab "RealSense camera", as in the web: color, depth and point cloud of every chosen App, each with its own on and off, received only while the tab is open.

### Changed

- **Breaking**: the headers are in the folders that all drivers have: `realsense_base_hardware.hpp`, `realsense_hardware.hpp` are in `realsense_srf/hardware/`, `realsense_sensor.hpp` is in `realsense_srf/devices/sensor/`. The stand-in of the simulator is in `realsense_srf/simulator/hardware/`. Classes are unchanged.
- The texts of the viewer plugins are in `configs/lang/` (were in `artifacts/lang/`). A plugin gives the folder to the viewer (`add_lang` of srf-viz), so they are read at start and not built in.
- Web: the live points in the 3D view go along when the robot or its arm moves between two clouds: the old place stayed until the next cloud came. They are read and drawn by `drawCloudAt` of srf-viz (needs the srf-viz that has it).
- Web: the panel, the tab and the live points are classes, one a file, given as `export default` (`SrfViz.PluginDefinition` of srf-viz); the names of the elements start with `realsense-srf-`. They look and work as before.
- Qt: the live points of every App that is drawn, with a column in the table of Apps, as in the web (needs the srf-viz with `AppOverlays::add_column`).
- Qt: the switch `Points` above the views, and the points are drawn as squares that hide what is behind them, all of them (were 30,000 at most), as in the web. Needs the srf-viz with `SceneCanvas`.
- Qt: the points follow the slider "point size" of the 3D view (srf-viz).
- `RealSenseNode` is a `LifecycleNode` (srf-engine): active with the first frame, inactive while the camera is away or sends nothing, and it can be switched off with `realsense/change_state`. It starts by itself as before. The color and depth topics now name the node as their publisher.
- The sensor is a `srf_engine::device::Sensor` and registers with `context.devices()` (was `context.sensors()`).
- **Breaking**: one pattern for the names of all drivers: `RealSenseCamera` → `RealSenseBaseHardware`, `RealSenseDevice` → `RealSenseHardware`, `SimulatedRealSense` → `SimulatedRealSenseHardware`, and their files likewise (`..._hardware`, `..._sensor`); the folder `sim/` is `simulator/` (`realsense_srf/simulator/`, target `realsense_srf::simulator`, namespace `simulator`); target `realsense_srf::device` is `realsense_srf::hardware`, CMake option `REALSENSE_SRF_BUILD_HARDWARE`.
- The depth picture of the web tab is drawn by `drawDepth` of srf-viz, and needs a srf-viz that has it. It looks as before.
- The web plugin is written in TypeScript with SWC (`viz/web/front/*.ts`) and built into one file, `artifacts/viz/web/realsense_srf.js`, served as `/realsense_srf.js` (was `/plugins/realsense.js`). It looks and works as before, and needs a srf-viz that serves `/swc.js`.
- The texts of the viewer plugins are in `artifacts/lang/`, one file per language, and shown in the language of the viewer (see "Texts in other languages" of srf-engine).
- The web viewer's camera tab and the terminal viewer's screen are called "RealSense Camera" (were "Camera" and "RealSense (카메라)"). Their ids (`camera`, `realsense`) are unchanged, so stored layouts keep working.
- Name remapping (`Context::Options::remappings` of srf-engine) also covers the topics the sensor publishes: color, depth and diagnostics. The point cloud keeps working when color or depth is renamed.
- The node headers end in `_node` like their classes: `realsense_srf/nodes/realsense.hpp` → `realsense_node.hpp`, `nodes/depth_processor.hpp` → `depth_processor_node.hpp` (`RealSenseNode`, `DepthProcessorNode` unchanged).
- Follows the renamed engine and viewer libraries: `srf_engine::` / `srf_engine::srf_engine`, viewer plugins on `srf_viz::qt`, `srf_viz::tui` and `srf_viz::web` (ROS-style: repo name = include folder = namespace = CMake target). Wire, topic, service and action names are unchanged.

### Added

- Simulated RealSense: wrong matches, measured on a real D435 with a hand in front of it. What is nearer than `min_z`, and the stereo shadows, were clean zeros; now small blobs of random depth are scattered there (`DepthModel::false_ratio`, `false_shadow_ratio`, `false_size`, `false_held_ratio`; 0 = off, D405: off, not measured). On for the D435, and the left edge of every image is such a shadow: all noisy D435 depth differs from before for the same seed.
- `RealSenseDevice` opens the camera again by itself: not there at the start, a start that failed, unplugged, or no frames for 2 s. It used to end for good. The same camera first, no old images, stamps never back, the calibration read again; `stop()` ends the search and returns within 2 s. `disconnect()` stops the search too.
- `diagnostics` tells starting, streaming, disconnected (looking for it, since when and why), reconnected (how often) and stopped on purpose apart, and says when the camera hangs on USB 2: values `state`, `waiting`, `reconnects`, `usb`; the same in `RealSenseStats`. A camera that is missing from the start is reported now.
- Two `RealSenseDevice` without a `serial` in one process take two different cameras.
- `RealSenseDevice::Options::color_encoding`: `"rgb8"` hands out the color as the camera gave it, for lossless recordings. The default stays `"jpeg"`.

### Fixed

- Qt: the switches of the streams and of the depth steps do not hold up the window while the robot does not answer.
- Decimated depth is the median of the measured pixels in each cell. It was the top-left pixel alone: three quarters of the measurements were thrown away, and the point cloud sat half a source pixel to one side (1.2 mrad at 848×480 with `depth_decimation = 2`). Recordings made before keep the old depth; their lens centre is `cx / 2`, not what `scaled()` gives.
- `RealSenseDevice` always holds the newest frame. An untaken one used to stay, so the first image after switching `enable_color` / `enable_depth` back on (or after creating the node later than `start()`) showed an old scene.

### Added

- `RealSenseNode` publishes `camera/color/camera_info` and `camera/depth/camera_info` (`sensor_msgs/CameraInfo`) with every image: the unit's factory calibration, or the fields of view without one. Off with `enable_color_info` / `enable_depth_info`.
- `pointcloud.allow_no_texture_points` of `RealSenseNode` (default `false`, name and meaning of ROS realsense2_camera): keeps the depth points outside the color image, with rgb 0.
- Simulated RealSense: `calibration()` with the lenses it draws with (the ideal pinhole put its color 0.7° beside the shapes), `exposure` (motion blur) and `auto_exposure_target`, both off by default.
- The point cloud uses the unit's factory calibration (`RealSenseCamera::calibration()`): lens centers and the depth → color pose instead of an ideal pinhole. On the measured D435 colors sat 1.2° (4 cm at 2 m) beside their shapes, and RGB-D odometry turned by 5–19° over 60–100 m.
- Simulated RealSense: D435 depth noise measured on a real hand-held D435 (values in README "Simulator") — noise added to the disparity, about three times larger on surfaces without fine texture (`plain_sigma`), growing faster than z² beyond `noise_range` elsewhere, partly staying while the camera is still (`held_ratio`), and smooth over a matching window (averaging nearby points no longer removes it), 1/32 px disparity steps, a band of holes and flying pixels at depth edges, a few holes; each a `DepthModel` field in pixels of the 848-wide stream, 0 = off (D405: off, not measured). The camera follows the body's roll and pitch (`CameraMount::base_tilt`). `SimulatedRealSenseOptions::mount_error_m` / `mount_error_deg` (default 0) put the real camera off its URDF pose. All of them are in `noise_summary()`.
- One-step build: when srf-engine is not next to the repo, CMake fetches it from GitHub (`SRF_ENGINE_GIT_TAG`, default `main`); README "Quick start" and FetchContent usage.
- Depth processing: `realsense_srf::DepthProcessorNode` and the pure functions behind it (`depth_processing.hpp`: `process_depth`, `fit_floor`, `fill_depth_gaps`) — mask the robot's own pixels, range limit, floor-plane fit that corrects the camera pose, body box, gap filling and color alignment, each step a runtime parameter; publishes `…/process`, `…/process/pose`, the corrected camera TF and a diagnostics status. The web RealSense panel gets a toggle per step.
- Viewer plugins for srf-viz (`viz/`): Qt `realsense_srf::viz_qt`, terminal `realsense_srf::viz_tui` and web `realsense_srf::viz_web` (`plugins/realsense.js`) — the driver's diagnostics status at a glance; built only where the srf-viz targets exist.
- `realsense_srf::RealSenseNode`: one node that starts the camera and registers its sensor with `context.sensors()`, configured through srf parameters.
- Device: `RealSenseDevice` (color + depth through librealsense2, decimation and JPEG encoding on a worker thread) behind the `RealSenseCamera` interface, so a simulator stand-in can be plugged in; built only when librealsense2 is found.
- `RealSenseSensor`: publishes color and depth `srf::msgs::Image` topics and a `DiagnosticArray` once a second.
- Frame helpers: JPEG encoding (libjpeg), nearest-neighbour decimation, depth-to-color alignment and the D435 stereo shadow model.
- Tests (`realsense_srf_tests`): depth-to-color alignment.

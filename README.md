# realsense-srf

Intel **RealSense D400** depth camera driver for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework. Developed and tested on the D435.

| Layer | Class / header | What it does |
|---|---|---|
| **Node** | `realsense_srf::RealSenseNode` | **The one thing to create.** Starts the camera, creates the sensor below and registers it with `context.sensors()`; unregisters on destruction. Configured through srf parameters. |
| Device | `realsense_srf::RealSenseDevice` | Streams color + depth through librealsense2. A worker thread decimates color and JPEG-encodes it, keeps depth as raw 16UC1 mm, and holds only the latest frame of each. |
| Device interface | `realsense_srf::RealSenseCamera` | What the sensor node talks to. Implement it to plug in a simulator stand-in. |
| Sensor node | `realsense_srf::RealSenseSensor` | An `srf::sensor::Sensor` that publishes color and depth `srf::msgs::Image` topics and a `DiagnosticArray` once a second. |
| Frame helpers | `frame_encode.hpp` | JPEG encoding (libjpeg) and nearest-neighbour decimation for RGB and Z16 buffers. |
| Depth helpers | `align_depth.hpp` | Header-only: re-project depth into the color camera (`align_depth_to_color`) and model the D435 stereo shadow (`stereo_shadow`). Unit-tested. |
| Depth processing | `realsense_srf::DepthProcessorNode`, `depth_processing.hpp` | Optional second node: masks the robot's own pixels, limits range, fits the floor to correct the camera pose, drops the robot's body, fills small gaps and aligns depth to color — each step a parameter you can switch at runtime. See [Depth processing](#depth-processing). |

The interface, node and helpers build without librealsense2, so a simulator can reuse them; only `RealSenseDevice` needs the SDK.

## Topics

| Topic (default) | Type | Frame | Notes |
|---|---|---|---|
| `camera/color/image_raw` | `Image` (`jpeg`, or `rgb8`/`bgr8`) | `camera_color_optical_frame` | every new frame |
| `camera/depth/image_rect_raw` | `Image` (`16UC1`, mm) | `camera_depth_optical_frame` | at most every `depth_period` s |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: serial, firmware, frame counts, fps, frame age, topics |

Images carry the capture time (system time; librealsense global time when the camera provides it) so they can be matched with TF at that instant. All names are constructor arguments of `RealSenseSensor`.

## Depth processing

A wrist or body depth camera on a robot runs into the same problems every time: it sees its own gripper and body, its mount is never exactly where the drawing says (a 1° roll lifts one side of the floor by 2–3 cm, which then looks like an object), and transparent or shiny objects come back as fragments. `DepthProcessorNode` fixes those once, on the topics, so every consumer — detector, grasp planner, viewer — sees the same frame the same way:

```
camera/depth/image_rect_raw ─► mask ─► range ─► floor fit ─► body ─► fill gaps ─► align to color ─► camera/depth/image_rect_raw/process
                                                    └─► TF base_link → camera_color_optical_frame_fitted   (+ …/process/pose JSON per frame)
```

```cpp
#include "realsense_srf/depth_processor_node.hpp"

realsense_srf::DepthProcessorNode depth(context, "depth_processor", {
    {"floor_fit", true}, {"floor_z", -0.01},                                   // base_link is 1 cm above the floor
    {"body_filter", true}, {"body_box", std::vector<double>{-0.22, 0.09, 0.16}},  // x_min, x_max, |y| in base_link
});
// Robot-specific pixels whose shape changes at runtime (e.g. a gripper): give them per frame
depth.set_mask_provider([&](const srf::Buffer& tf, double stamp) { return my_gripper_polygons(tf, stamp); });
```

| Parameter (default) | Step |
|---|---|
| `mask` (true) | drop the polygons from `set_mask_provider` (depth image, 0–1000 coordinates) |
| `range_filter` (true), `max_range_m` (3.0) | drop depth beyond the range |
| `floor_fit` (false), `floor_z` (-0.01) | RANSAC floor plane within ±6 cm → correct the camera pose; skipped when the correction would exceed 5° or 4 cm |
| `body_filter` (false), `body_box` ([]) | drop points inside `[x_min, x_max, |y|]` of `base_frame` |
| `fill_holes` (true), `fill_max_gap_px` (4), `fill_max_depth_diff_m` (0.03) | fill empty runs up to 4 px when both ends are within 3 cm — joins one object's fragments, keeps object-to-floor gaps |
| `color_hfov_deg` (70.36), `depth_hfov_deg` (89.90), `depth_vfov_deg` (58.63) | camera model (principal point at the image center; D435 at 640×360) |
| topics and frames | `color_topic`, `depth_topic`, `output_topic`, `output_frame`, `base_frame`, `color_frame`, `depth_frame` |

Every step is a node parameter, so it can be switched while running (parameter services, `srf param set`, or the RealSense viewer panel). The node also publishes a `"RealSense depth processing"` diagnostics status. It only reads topics and TF, so it runs the same on the real camera, a simulator stand-in and a played-back bag. The functions behind it (`process_depth`, `fit_floor`, `fill_depth_gaps`) are pure and can be used without the node.

## Quick start

One command line — srf-engine is fetched automatically on the first configure if it is not next to this repo:

```bash
# system packages: libjpeg (+ librealsense2 for the real camera; without it everything but the device builds)
brew install jpeg-turbo librealsense      # macOS
sudo apt install libjpeg-dev librealsense2-dev   # Ubuntu (librealsense2 from Intel's apt repository)
git clone https://github.com/dooboostore-robotics/realsense-srf.git && cd realsense-srf
cmake -S . -B build && cmake --build build -j && ctest --test-dir build
```

## Requirements

- C++20, CMake ≥ 3.25
- [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf::core`)
- libjpeg (`find_package(JPEG)`)
- librealsense2 for the real device (optional at build time)

## Use it in your srf project

With CMake's FetchContent — nothing to clone by hand (srf-engine comes along unless your project already has `srf::core`):

```cmake
include(FetchContent)
FetchContent_Declare(realsense_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/realsense-srf.git GIT_TAG main)
FetchContent_MakeAvailable(realsense_srf)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
```

Or as a git submodule next to srf-engine (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does):

```bash
git submodule add https://github.com/dooboostore-robotics/realsense-srf.git realsense-srf
```

```cmake
add_subdirectory(../srf-engine srf_engine_build)
add_subdirectory(../realsense-srf realsense_srf_build)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
if(TARGET realsense_srf::device)              # librealsense2 was found
  target_link_libraries(my_robot PRIVATE realsense_srf::device)
  target_compile_definitions(my_robot PRIVATE MY_ROBOT_HAS_REALSENSE=1)
endif()
```

```cpp
#include "realsense_srf/realsense_device.hpp"
#include "realsense_srf/realsense_node.hpp"

realsense_srf::RealSenseDevice::Options options;   // device defaults below
realsense_srf::RealSenseNode camera(context, std::make_unique<realsense_srf::RealSenseDevice>(options));
// ...create your other nodes, then run the hardware loops once:
context.sensors().start();
```

That's it: the node publishes the topics above. Override names and rates with srf parameters (second and third constructor arguments are the node name and a parameter map):

| Parameter | Default |
|---|---|
| `color_topic` / `depth_topic` | `camera/color/image_raw` / `camera/depth/image_rect_raw` |
| `color_frame` / `depth_frame` | `camera_color_optical_frame` / `camera_depth_optical_frame` |
| `diagnostics_topic` | `diagnostics` |
| `period` | `1/30` s — how often new frames are picked up |
| `depth_period` | `0.2` s — depth publish interval |

### `RealSenseDevice::Options`

| Field | Default | Meaning |
|---|---|---|
| `width`, `height` | `640`, `480` | Depth stream size. |
| `color_width`, `color_height` | `320`, `240` | Color stream size (captured at publish size; no extra resize). |
| `fps` | `15` | Stream rate for both. |
| `jpeg_quality` | `70` | Color JPEG quality. |
| `color_decimation` | `1` | Extra color decimation factor. |
| `depth_decimation` | `4` | Depth decimation factor (640×480 → 160×120). |
| `enable_color`, `enable_depth` | `true` | Turn a stream off. |
| `serial` | `""` | Pick a device by serial; empty = first device. |

### CMake options

| Option | Default | Meaning |
|---|---|---|
| `REALSENSE_SRF_BUILD_DEVICE` | `ON` | Build `realsense_srf::device` when librealsense2 is found. |
| `REALSENSE_SRF_LIBREALSENSE_ROOT` | — | librealsense2 install prefix, if CMake and pkg-config can't find it. |
| `REALSENSE_SRF_BUILD_TESTS` | `ON` when top-level | Build the unit tests. |

Executables that link `realsense_srf::device` get an rpath to librealsense2, so no `LD_LIBRARY_PATH` is needed.

## Current limits

- Stream profiles are requested exactly as configured. If the camera doesn't support that size/rate, start fails (logged) and the robot runs without a camera. Falling back to the closest supported profile, as `realsense-ros` does, is planned.
- Intrinsics are not published yet; consumers (and `DepthProcessorNode`) use a field-of-view camera model. Reading them from the device is planned.

## Viewer plugins

Optional panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers — Qt, terminal and web — showing the camera's `diagnostics` status (from `RealSenseSensor`): level and message, **color / depth fps and frame age**, frame counts, serial, firmware and topics. "no data" when nothing arrived for 3 s. They only read topics, never the device, so they work from a viewer on another machine.

When a `DepthProcessorNode` runs, the web panel also shows its steps with an on/off toggle each (through the node's parameters, `params/set`) and this frame's floor correction and filled pixels (`<output_topic>/pose`, which the plugin forwards).

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `realsense_srf::viz_qt` (`viz/qt/realsense_srf_qt_plugin.hpp`) | `realsense_srf::viz::register_qt_plugin(registry);` | `realsense` (dock "RealSense") |
| Terminal | `realsense_srf::viz_tui` (`viz/tui/realsense_srf_tui_plugin.hpp`) | `realsense_srf::viz::register_tui_plugin(registry);` | `realsense` (tab "RealSense") |
| Web | `realsense_srf::viz_web` (`viz/web/realsense_srf_web_plugin.hpp`) | `realsense_srf::viz::register_web_plugin(registry);` | `realsense` (panel "RealSense") |

Each `register_*_plugin` takes an optional status name — the node's `diagnostics_name`, default `"RealSense D435"` (the web one takes `RealSenseWebOptions{status_name, depth_processor, processed_topic}`). The web plugin is a `srf::viz_web::VizWebPlugin`: its `configure()` adds this repo's `viz/web/www` (holding `plugins/realsense.js`) to the gateway's static folders, so the app needs no copy of the JS.

Each library is built only where its srf-viz target exists (`srf::viz`, `srf::viz_tui`, `srf::viz_web`). The viewer apps are built inside the srf-viz build, which does not add this driver, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/realsense-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_viz)
target_link_libraries(my_viz_web PRIVATE realsense_srf::viz_web)   # or realsense_srf::viz_qt · realsense_srf::viz_tui
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`, which builds the plugins when srf-viz was added before the driver. Example: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Simulator

Implement `realsense_srf::RealSenseCamera` with your renderer (fill `RealSenseImage` with JPEG/RGB color and 16UC1 depth, set `stamp` to the render time) and hand a reference to the same `RealSenseNode` (`RealSenseNode node(context, my_sim_camera);` — borrowed, not owned). `align_depth.hpp` and `stereo_shadow` help make simulated depth look like the D435's.

## Build and test on its own

```bash
cmake -S . -B build          # srf-engine: next to this repo, -DSRF_ENGINE_DIR=/path, or fetched from GitHub (-DSRF_ENGINE_GIT_TAG=main)
cmake --build build -j
ctest --test-dir build
```

## Layout

```
include/realsense_srf/  realsense_node.hpp  realsense_camera.hpp  realsense_device.hpp  realsense_sensor.hpp  frame_encode.hpp  align_depth.hpp
                        depth_processing.hpp  depth_processor_node.hpp
src/                    realsense_node.cpp  realsense_device.cpp  realsense_sensor.cpp  frame_encode.cpp  depth_processing.cpp  depth_processor_node.cpp
tests/                  test_align_depth.cpp  test_depth_processing.cpp  test_depth_processor_node.cpp
viz/                    viewer plugins: qt/ tui/ web/ (+ web/www/plugins/realsense.js) — see "Viewer plugins"
```

## License

MIT — see [LICENSE](LICENSE).

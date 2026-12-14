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

The interface, node and helpers build without librealsense2, so a simulator can reuse them; only `RealSenseDevice` needs the SDK.

## Topics

| Topic (default) | Type | Frame | Notes |
|---|---|---|---|
| `camera/color/image_raw` | `Image` (`jpeg`, or `rgb8`/`bgr8`) | `camera_color_optical_frame` | every new frame |
| `camera/depth/image_rect_raw` | `Image` (`16UC1`, mm) | `camera_depth_optical_frame` | at most every `depth_period` s |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: serial, firmware, frame counts, fps, frame age, topics |

Images carry the capture time (system time; librealsense global time when the camera provides it) so they can be matched with TF at that instant. All names are constructor arguments of `RealSenseSensor`.

## Requirements

- C++20, CMake ≥ 3.25
- [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf::core`)
- libjpeg (`find_package(JPEG)`)
- librealsense2 for the real device (optional at build time)

## Use it in your srf project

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
- Intrinsics are not published yet; consumers use their own camera model. Reading them from the device is planned.

## Viewer plugins

Optional panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers — Qt, terminal and web — showing the camera's `diagnostics` status (from `RealSenseSensor`): level and message, **color / depth fps and frame age**, frame counts, serial, firmware and topics. "no data" when nothing arrived for 3 s. They only read topics, never the device, so they work from a viewer on another machine.

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `realsense_srf::viz_qt` (`viz/qt/realsense_srf_qt_plugin.hpp`) | `realsense_srf::viz::register_qt_plugin(registry);` | `realsense` (dock "RealSense") |
| Terminal | `realsense_srf::viz_tui` (`viz/tui/realsense_srf_tui_plugin.hpp`) | `realsense_srf::viz::register_tui_plugin(registry);` | `realsense` (tab "RealSense") |
| Web | `realsense_srf::viz_web` (`viz/web/realsense_srf_web_plugin.hpp`) | `realsense_srf::viz::register_web_plugin(registry);` | `realsense` (panel "RealSense") |

Each `register_*_plugin` takes an optional status name — the node's `diagnostics_name`, default `"RealSense D435"`. The web plugin is a `srf::viz_web::VizWebPlugin`: its `configure()` adds this repo's `viz/web/www` (holding `plugins/realsense.js`) to the gateway's static folders, so the app needs no copy of the JS.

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
cmake -S . -B build          # finds srf-engine next to this repo, or -DSRF_ENGINE_DIR=/path/to/srf-engine
cmake --build build -j
ctest --test-dir build
```

## Layout

```
include/realsense_srf/  realsense_node.hpp  realsense_camera.hpp  realsense_device.hpp  realsense_sensor.hpp  frame_encode.hpp  align_depth.hpp
src/                    realsense_node.cpp  realsense_device.cpp  realsense_sensor.cpp  frame_encode.cpp
tests/                  test_align_depth.cpp
viz/                    viewer plugins: qt/ tui/ web/ (+ web/www/plugins/realsense.js) — see "Viewer plugins"
```

## License

MIT — see [LICENSE](LICENSE).

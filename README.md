English · [한국어](README_KO.md)

# realsense-srf

**Color, and how far away it is.** The driver for Intel RealSense D400 depth cameras. Developed and tested on the D435. [See it on the site](https://dooboostore-robotics.github.io/package/realsense-srf).

![Left: color picture of a room with a robot gripper. Right: the same view as depth](docs/images/front/hero.jpg)

*Color and depth from a camera on a robot arm. Blue is near. Simulation.*

| Three topics | Cleaner depth | Measured errors |
|---|---|---|
| Color as JPEG, depth in millimetres, and a colored point cloud. Switch each one on or off while it runs. | An optional node leaves out the gripper and the robot’s body, and corrects a tilted mount from the floor. | How noisy the depth is, and where false depth shows up, is in [Measured](#measured). |

## Try it: without a camera

The tests feed made-up frames to the node that cleans up depth:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j 4
SRF_TEST_FILTER=depth_processor ./build/realsense_srf_tests
```

```text
running 38 tests
[ OK ] depth_processor_node_publishes_processed_depth
[ OK ] depth_processor_node_diagnostics_period_live_topics_read_only
all tests passed (2 ran)
```

[Getting started](#getting-started) lists what to install first. With a real camera, continue at [Use it in your srf project](#use-it-in-your-srf-project).

## What is inside

Intel **RealSense D400** depth camera driver for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework. Developed and tested on the D435.

| Layer | Class / header | What it does |
|---|---|---|
| **Node** | `realsense_srf::RealSenseNode` | **The one thing to create.** Starts the camera, creates the sensor below and registers it with `context.devices()`; unregisters on destruction. Configured through srf parameters. |
| Device | `realsense_srf::RealSenseHardware` | Streams color + depth through librealsense2. A worker thread decimates color and JPEG-encodes it, keeps depth as raw 16UC1 mm, and holds only the latest frame of each. |
| Device interface | `realsense_srf::RealSenseBaseHardware` | What the sensor node talks to. Implement it to plug in a simulator stand-in. |
| Sensor node | `realsense_srf::RealSenseSensor` | An `srf_engine::device::Sensor` that publishes color and depth `srf_engine::msgs::Image` topics and a `DiagnosticArray` once a second. |
| Frame helpers | `frame_encode.hpp` | JPEG encoding (libjpeg), nearest-neighbour decimation for RGB, and median decimation for Z16 (empty pixels left out, two surfaces never mixed). |
| Depth helpers | `align_depth.hpp` | Header-only: re-project depth into the color camera (`align_depth_to_color`) and model the D435 stereo shadow (`stereo_shadow`). Unit-tested. |
| Depth processing | `realsense_srf::DepthProcessorNode`, `depth_processing.hpp` | Optional second node: masks the robot's own pixels, limits range, fits the floor to correct the camera pose, drops the robot's body, fills small gaps and aligns depth to color — each step a parameter you can switch at runtime. See [Depth processing](#depth-processing). |

The interface, node and helpers build without librealsense2, so a simulator can reuse them; only `RealSenseHardware` needs the SDK.

## Flow

```mermaid
flowchart LR
    C["D400 camera<br/>USB"] --> D["RealSenseHardware<br/>newest frame"]
    S["simulator"] -.-> N
    D --> N["RealSenseNode"]
    N -->|color, depth| P["DepthProcessorNode<br/>optional"]
    T["TF"] --> P
    P -->|depth/…/process| U["detector<br/>grasp planner"]
    N -->|images, points<br/>camera_info| V["SLAM, viewer"]
```

Parts, threads, a frame from the camera to the topics and what happens after an unplug: [architecture](docs/architecture.md). Measured depth noise and false depth: [Measured](#measured).

## Topics

| Topic (default) | Type | Frame | Notes |
|---|---|---|---|
| `camera/color/image_raw` | `Image` (`jpeg`, or `rgb8`/`bgr8`) | `camera_color_optical_frame` | every new frame |
| `camera/depth/image_rect_raw` | `Image` (`16UC1`, mm) | `camera_depth_optical_frame` | at most every `depth_period` s |
| `camera/color/camera_info` · `camera/depth/camera_info` | `CameraInfo` | that of the image | with every image, same stamp: the lens of that image (the unit's factory calibration, else the fields of view below). Switch: `enable_color_info` · `enable_depth_info` |
| `camera/depth/color/points` | `PointCloud2` | `camera_depth_optical_frame` | only with `pointcloud` on, see [Point cloud](#point-cloud) |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: state, serial, firmware, frame counts, fps, frame age, topics |

Images carry the capture time (system time; librealsense global time when the camera provides it) so they can be matched with TF at that instant. All names are [node parameters](#use-it-in-your-srf-project).

## Depth processing

A wrist or body depth camera on a robot runs into the same problems every time: it sees its own gripper and body, its mount is never exactly where the drawing says (a 1° roll lifts one side of the floor by 2–3 cm, which then looks like an object), and transparent or shiny objects come back as fragments. `DepthProcessorNode` fixes those once, on the topics, so every consumer — detector, grasp planner, viewer — sees the same frame the same way:

```
camera/depth/image_rect_raw ─► mask ─► range ─► floor fit ─► body ─► fill gaps ─► align to color ─► camera/depth/image_rect_raw/process
                                                    └─► TF base_link → camera_color_optical_frame_fitted   (+ …/process/pose JSON per frame)
```

```cpp
#include "realsense_srf/nodes/depth_processor_node.hpp"

realsense_srf::DepthProcessorNode depth(context, "depth_processor", {
    {"floor_fit", true}, {"floor_z", -0.01},                                   // base_link is 1 cm above the floor
    {"body_filter", true}, {"body_box", std::vector<double>{-0.22, 0.09, 0.16}},  // x_min, x_max, |y| in base_link
});
// Robot-specific pixels whose shape changes at runtime (e.g. a gripper): give them per frame
depth.set_mask_provider([&](const srf_tf::Buffer& tf, double stamp) { return my_gripper_polygons(tf, stamp); });
```

| Parameter (default) | Step |
|---|---|
| `mask` (true) | drop the polygons from `set_mask_provider` (depth image, 0–1000 coordinates) |
| `range_filter` (true), `max_range_m` (3.0) | drop depth beyond the range |
| `floor_fit` (false), `floor_z` (-0.01) | RANSAC floor plane within ±6 cm → correct the camera pose; skipped when the correction would exceed 5° or 4 cm |
| `body_filter` (false), `body_box` ([]) | drop points inside `[x_min, x_max, |y|]` of `base_frame` |
| `fill_holes` (true), `fill_max_gap_px` (4), `fill_max_depth_diff_m` (0.03) | fill empty runs up to 4 px when both ends are within 3 cm — joins one object's fragments, keeps object-to-floor gaps |
| `diagnostics_period` (1.0), `data_timeout` (2.0) | diagnostics interval [s]; a processed frame older than this is "stale" |
| `color_hfov_deg` (70.36), `depth_hfov_deg` (89.90), `depth_vfov_deg` (58.63) | camera model of this node: principal point at the image center; D435 at 640×360. It does not read `camera_info` or the unit's factory calibration |
| topics and frames | `color_topic`, `depth_topic`, `output_topic`, `output_frame`, `base_frame`, `color_frame`, `depth_frame` (read-only) |

Every step is a node parameter, so it can be switched while running (parameter services, `srf param set`, or the RealSense viewer panel). The node also publishes a `"RealSense depth processing"` diagnostics status. It only reads topics and TF, so it runs the same on the real camera, a simulator stand-in and a played-back bag. The functions behind it (`process_depth`, `fit_floor`, `fill_depth_gaps`) are pure and can be used without the node.

## Getting started

Copy the blocks in order. Each one was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines — no camera needed.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git, zlib, zstd and libsodium (for srf-engine) and libjpeg. [librealsense2](https://github.com/IntelRealSense/librealsense) is optional: only the real camera device (`realsense_srf::hardware`) needs it — without it everything else builds, including the node, the depth processing and the tests.

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium jpeg-turbo
```

Optional, for a real D435: `brew install librealsense`.

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev libjpeg-dev
```

Optional, for a real D435: `librealsense2-dev` from Intel's apt repository — see the [librealsense Linux install guide](https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md). The steps below were run without it.

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/realsense-srf.git && cd realsense-srf
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The driver needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine). If a checkout sits next to this repo (`../srf-engine`, or `-DSRF_ENGINE_DIR=/path`) it is used; otherwise the first configure downloads it from GitHub (`-DSRF_ENGINE_GIT_TAG=main`), so it needs network access. The same goes for [srf-tf](https://github.com/dooboostore-robotics/srf-tf) (`../srf-tf`, or `-DSRF_TF_DIR=/path`). It prints `realsense_srf: device enabled (librealsense2)` or `librealsense2 not found — device disabled (interface and node still build)`. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`realsense_srf_tests`: depth→color alignment, stereo shadow, decimation, floor fitting, gap filling, the point cloud, both nodes, and `RealSenseHardware` against a fake camera).

### 6. Try it

```bash
SRF_TEST_FILTER=depth_processor ./build/realsense_srf_tests
```

This runs `DepthProcessorNode` on synthetic depth and color frames with a TF tree, the way it runs on the robot, and checks the processed depth image and its pose report. You should see `[ OK ] depth_processor_node_publishes_processed_depth` and `all tests passed (2 ran)`. With librealsense2 installed and a D435 plugged in, create `RealSenseNode` with `RealSenseHardware` as shown in [Use it in your srf project](#use-it-in-your-srf-project).

### 7. Use it in your project

With CMake's FetchContent — nothing to clone by hand (srf-engine and srf-tf come along unless your project already has `srf_engine::srf_engine` and `srf_tf::srf_tf`):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(realsense_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/realsense-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(realsense_srf)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
if(TARGET realsense_srf::hardware)              # librealsense2 was found
  target_link_libraries(my_robot PRIVATE realsense_srf::hardware)
  target_compile_definitions(my_robot PRIVATE MY_ROBOT_HAS_REALSENSE=1)
endif()
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does), srf-engine and srf-tf first:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-tf.git libs/srf-tf
git submodule add https://github.com/dooboostore-robotics/realsense-srf.git libs/realsense-srf
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-tf)
add_subdirectory(libs/realsense-srf)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds. The code to create the node is in the next section.

### 8. Troubleshooting

- **`CMake 3.25 or higher is required`** — your CMake is too old (Ubuntu 22.04 ships 3.22). Install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The first configure hangs or fails at `srf_engine`** — it is cloning srf-engine from GitHub. Check the network/proxy, or clone it yourself next to this repo (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) and configure again.
- **`Could NOT find JPEG`** — install `jpeg-turbo` (macOS) / `libjpeg-dev` (Ubuntu). With a CMake that is not from Homebrew, also pass `-DCMAKE_PREFIX_PATH="$(brew --prefix jpeg-turbo)"`.
- **`librealsense2 not found — device disabled`** — expected without the SDK. If it is installed somewhere CMake and pkg-config don't look, pass `-DREALSENSE_SRF_LIBREALSENSE_ROOT=/path/to/prefix`.
- **The camera does not start (the reason is in the log and on `diagnostics`)** — most often the requested stream size/rate is not supported by your camera, or by a USB 2 link; change `RealSenseHardware::Options` (see below). The driver keeps trying every second.
- **Strange errors after switching compilers or CMake versions** — configure into a new build directory or delete `build/`.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## Use it in your srf project

Add the library to your build as in [Getting started › 7](#7-use-it-in-your-project), then create the node:

```cpp
#include "realsense_srf/hardware/realsense_hardware.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "srf_engine/device/device_manager.hpp"  // context.devices()

realsense_srf::RealSenseHardware::Options options;   // device defaults below
realsense_srf::RealSenseNode camera(context, std::make_unique<realsense_srf::RealSenseHardware>(options));
// ...create your other nodes, then run the hardware loops once:
context.devices().start();
```

That's it: the node publishes the topics above. Override names and rates with srf parameters (second and third constructor arguments are the node name and a parameter map):

| Parameter | Default |
|---|---|
| `camera_name` | `camera` — prefix of the default topics and frames below; give each camera its own when a robot has two (read-only) |
| `color_topic` / `depth_topic` | `camera/color/image_raw` / `camera/depth/image_rect_raw` (read-only) |
| `color_frame` / `depth_frame` | `camera_color_optical_frame` / `camera_depth_optical_frame` (read-only) |
| `diagnostics_topic` | `diagnostics` (read-only) |
| `period` | `1/30` s — how often new frames are picked up |
| `depth_period` | `0.2` s — depth publish interval |
| `enable_color` / `enable_depth` | `true` — a stream that is off is neither taken nor published (changeable) |
| `enable_color_info` / `enable_depth_info` | `true` — `camera_info` next to each image (changeable) |
| `pointcloud` | `false` — publish the colored point cloud (changeable) |
| `pointcloud_topic` | `camera/depth/color/points` |
| `mask_shadow` | `0.0` — fraction of the color width also hidden left of the robot mask: the D435 stereo shadow of a near gripper, which sometimes gets a wrong too-near depth (changeable) |
| `pointcloud.allow_no_texture_points` | `false` — as in ROS realsense2_camera: `true` keeps the depth points outside the color image (depth sees 90°, color 70°) with rgb 0. Readers must not take that rgb for black (changeable) |
| `pointcloud_period` | `0.0` s — at least this long between clouds (0 = every depth frame); each cloud keeps the full depth resolution (changeable) |
| `color_hfov_deg` / `depth_hfov_deg` / `depth_vfov_deg` | `70.36` / `89.90` / `58.63` — camera model of the point cloud (1 < value < 179) |

### Point cloud

With `pointcloud` on, `RealSenseNode` reads its own color and depth topics and publishes a `sensor_msgs/PointCloud2` (`x y z rgb`, FLOAT32, `point_step` 16, frame = depth optical, stamp = depth capture time). Behaviour and limits:

- The point count follows the published depth image: with the default `depth_decimation = 4` that is 160×120 (at most 19200 points). Lower `RealSenseHardware::Options::depth_decimation` for a denser cloud.
- Only depth/color pairs whose stamps differ by at most 0.02 s are used, and the `color_frame` ← `depth_frame` TF must exist at that time.
- Dropped: points falling outside the color image, points the color lens sees behind something nearer (tolerance 1 cm + 2 % of the distance), and points under the polygons of `set_mask_provider` (color image, 0–1000 coordinates).
- When input stamps jump back by more than 5 s (simulator reset, looping bag) processing starts over.

### `RealSenseHardware::Options`

| Field | Default | Meaning |
|---|---|---|
| `width`, `height` | `640`, `480` | Depth stream size. |
| `color_width`, `color_height` | `320`, `240` | Color stream size (captured at publish size; no extra resize). |
| `fps` | `15` | Stream rate for both. |
| `color_encoding` | `jpeg` | `jpeg`, or `rgb8`: the color as the camera gave it, for lossless recordings (848×480 at 30 fps = 37 MB/s). |
| `jpeg_quality` | `70` | Color JPEG quality. |
| `color_decimation` | `1` | Extra color decimation factor. |
| `depth_decimation` | `4` | Depth decimation factor (640×480 → 160×120). |
| `enable_color`, `enable_depth` | `true` | Turn a stream off. |
| `auto_exposure_priority` | `true` | `true`: in dim light the color stream (and the point cloud with it) drops below `fps` for a longer exposure. `false`: it keeps `fps`, the image gets darker. |
| `serial` | `""` | Pick a device by serial; empty = the first device that no other `RealSenseHardware` of this process uses. |

### Unplugged and plugged in again

`RealSenseHardware` opens the camera again by itself; the app does nothing. When the camera is not there at the start, does not start, is unplugged, or sends nothing for 2 s (5 s for the first frame), it looks for it every second until `stop()`:

- With `serial` it takes only that camera. Without, it waits for the one it had, and after 10 s takes any other that no `RealSenseHardware` of this process uses.
- Old images are not handed out, the frame counters go on, and stamps do not go back (unless the computer's clock was set back by more than 5 s). The calibration is read again; `RealSenseNode` uses the new one from the next image.
- `stop()` and `disconnect()` also end the search, and return within 2 s even while librealsense is opening the camera. That thread then finishes on its own, and the next `start()` gets the camera when it is done.
- `start()` returns after the first try, so `calibration()` is there when the camera is.

`diagnostics` (and so the status line of every viewer) says which it is, with `state`, `waiting` (s without frames), `reconnects` and `usb` among the values:

| `state` | Level | Message |
|---|---|---|
| `starting` | warning | `starting`, or `starting - looking for it (12 s): no camera on USB - plug it in` |
| `streaming` | ok | `streaming`, after a loss `streaming (reconnected: 2)` |
| `lost` | error | `disconnected - looking for it (12 s): …` with the reason |
| `stopped` | ok | `stopped on purpose` |

`RealSenseNode` has states ([lifecycle](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/lifecycle.md)): `active` with the first frame, `inactive` while the camera is away or sends nothing, and `active` again with the next first frame. `realsense/change_state` with `deactivate` stops all its topics with the camera still open, `cleanup` closes the camera; a node a person deactivated stays off until a person activates it. No app needs to do anything.

On a USB 2 port or cable the message ends in `USB 2: depth may not arrive, use a USB 3 port and cable`. Tested against a fake camera; how fast a real one comes back is not measured yet.

### CMake options

| Option | Default | Meaning |
|---|---|---|
| `REALSENSE_SRF_BUILD_HARDWARE` | `ON` | Build `realsense_srf::hardware` when librealsense2 is found. |
| `REALSENSE_SRF_LIBREALSENSE_ROOT` | — | librealsense2 install prefix, if CMake and pkg-config can't find it. |
| `REALSENSE_SRF_BUILD_TESTS` | `ON` when top-level | Build the unit tests. |

Executables that link `realsense_srf::hardware` get an rpath to librealsense2, so no `LD_LIBRARY_PATH` is needed.

## Current limits

- Stream profiles are requested exactly as configured. If the camera doesn't support that size/rate, start fails (logged, tried again every second) and the robot runs without a camera. Falling back to the closest supported profile, as `realsense-ros` does, is planned.
- `DepthProcessorNode` uses a field-of-view camera model, not the unit's factory calibration that `RealSenseNode` publishes as `camera_info` and uses for the point cloud.
- The `diagnostics` status is always called `RealSense D435`, also for another model or a second camera; `hardware_id` (the serial) tells them apart.

## Viewer plugins

![RealSense Camera tab of the web viewer with a simulated D435: color, depth and the colored point cloud, and the status panel on the right](docs/images/realsense-view.jpg)

*The web plugin with the simulated camera, in the multi-control-ws simulator. The black shapes are the gripper, too close for the depth camera. It ran at 8–10 fps here, with the simulator and the viewer on one busy laptop.*

Optional panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers — Qt, terminal and web — showing the camera's `diagnostics` status (from `RealSenseSensor`): level and message, **color / depth fps and frame age**, frame counts, serial, firmware and topics. "no data" when nothing arrived for 3 s. They only use topics and the nodes' parameter services, never the device, so they work from a viewer on another machine.

The web and Qt viewers have a tab **RealSense camera**: color, depth and point cloud of every chosen App side by side, each with its own on and off. Pictures are received only while the tab is open.

The Qt panel also has buttons that turn color, depth and the point cloud on and off. When a `DepthProcessorNode` runs, the Qt and web panels also show its steps with an on/off toggle each (through the node's parameters) and this frame's floor correction and filled pixels (`<output_topic>/pose`, which the plugin forwards).

The web plugin also adds a **RealSense Camera** tab: color, depth (the processed one when a `DepthProcessorNode` runs) and the colored point cloud (orbit, pan, zoom) with fps. A topic the browser has turned off shows "off — click to turn on"; clicking subscribes again.

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin id |
|---|---|---|---|
| Qt | `realsense_srf::viz_qt` (`viz/qt/realsense_srf_qt_plugin.hpp`) | `realsense_srf::viz::register_qt_plugin(registry);` | `realsense` (dock "RealSense" and tab "RealSense camera") |
| Terminal | `realsense_srf::viz_tui` (`viz/tui/realsense_plugin.hpp`) | `registry.add("realsense", [] { return std::make_unique<realsense_srf::viz::RealSenseTuiPlugin>(); });` | `realsense` (main menu → "RealSense Camera" screen) |
| Web | `realsense_srf::viz_web` (`viz/web/realsense_srf_web_plugin.hpp`) | `realsense_srf::viz::register_web_plugin(registry);` | `realsense` (tab "RealSense Camera", panel "RealSense") |

Each `register_*_plugin` takes an optional status name, the name in `diagnostics`, default `"RealSense D435"`. The Qt one also takes the names of the two nodes and the processed topic; the web one takes `RealSenseWebOptions{status_name, depth_processor, processed_topic, color_topic, depth_topic, points_topic}`. The web plugin is a `srf_viz::web::VizWebPlugin`: its `configure()` adds this repo's `artifacts/viz/web` (holding `realsense_srf.js`, built from `viz/web/front/*.ts`) to the gateway's static folders, so the app needs no copy of the JS.

Each library is built only where its srf-viz target exists (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`). The viewer apps are built inside the srf-viz build, which does not add this driver, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/realsense-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_viz)
target_link_libraries(my_viz_web PRIVATE realsense_srf::viz_web)   # or realsense_srf::viz_qt · realsense_srf::viz_tui
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`, which builds the plugins when srf-viz was added before the driver. Example: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Simulator

Implement `realsense_srf::RealSenseBaseHardware` with your renderer (fill `RealSenseImage` with JPEG/RGB color and 16UC1 depth, set `stamp` to the render time) and hand a reference to the same `RealSenseNode` (`RealSenseNode node(context, my_sim_camera);` — borrowed, not owned). `align_depth.hpp` and `stereo_shadow` help make simulated depth look like the D435's.

`simulator/` has such a camera for srf-simulator (`realsense_srf::simulator::SimulatedRealSenseHardware`, CMake target `realsense_srf::simulator`; its Qt panel is `realsense_srf::simulator_qt`). Its D435 depth noise is measured on a real hand-held D435 (848×480 decimated by 2, recordings of 2026-12-22 and 23) and lives in `DepthModel::d435()`; each field can be set to 0 to switch that effect off:

| Field | Value | Meaning |
|---|---|---|
| `depth_sigma`, `noise_range` | 1.7 mm at 1 m, 2.8 m | surfaces with fine texture (floors, desks): σ = `depth_sigma` · z² · (1 + (z / `noise_range`)²), 2 mm at 1 m, 10 mm at 2 m, never above the next row |
| `plain_sigma` | 9.5 mm at 1 m | surfaces without it (painted walls): σ = `plain_sigma` · z², 38 mm at 2 m, 0.15 m at 4 m. Which one applies is read from the rendered image |
| `correlation_width`, `correlation_height` | 21 × 15 px | neighbouring pixels share the error, so averaging nearby points does not remove it |
| `disparity_step` | 1/32 px | depth comes in steps (2.4 cm at 4 m) |
| `edge_band`, `flying_ratio` | 3 px, 0.02 | pixels without depth next to a depth edge; few of them get a depth in between |
| `hole_ratio` | 0.007 | share of small holes on plain surfaces |
| `held_ratio`, `held_distance` | 0.2, 5 px | this share of the noise stays from frame to frame until the image has moved that far |
| `false_ratio`, `false_size` | 0.02, 7 px | what is nearer than `min_z`, and its stereo shadow, has no depth except small blobs of wrong matches (mean area `false_size`²), each at one random depth between `min_z` and far |
| `false_shadow_ratio` | 0.004 | the same in the stereo shadow of everything else |
| `false_held_ratio` | 0.4 | this share of the blobs stays from frame to frame (until the image has moved `held_distance`) |

Pixels are those of the 848-wide stream and scale with `depth_width`. `SimulatedRealSenseOptions::exposure` (0.03 s on a real D435 indoors) smears the color image while the camera turns and `auto_exposure_target` lets its brightness follow the scene; both are off by default. `calibration()` gives the lenses the images are drawn with. `min_z` (14.2 cm) is that of the 640×360 stream; the 848-wide stream loses surfaces below 17 cm, so set `min_z = 0.169` when you simulate that one. More holes on dark surfaces and on shiny metal are not simulated (not measured), nor is that painted walls at 3 m are noisier (0.11 m measured on one wall, 0.07 m simulated).

## Measured

Real: one hand-held D435 on a laptop, recordings of 2026-12-23. Simulated: the same laptop, `SimulatedRealSenseHardware` with the noise above, a room with a 4.4 × 3.8 m maze, 8 runs per row. **Not measured yet**: CPU load, latency and frame rate on a robot, the accuracy of the depth against a ruler, the time a real camera takes to come back after an unplug.

False depth, in every 6th frame where more than 12 % of the image has no depth (something too near the camera):

| | Real D435 | `DepthModel::d435()` |
|---|---|---|
| Share of the pixels in such holes that get a wrong depth | 1.6–2.6 % (7 recordings; an 8th had no such frame) | `false_ratio` 2 % |

SLAM with this camera, by path and sensors (success = never more than 30 cm and 5° off):

| Path | Sensors | Success, simulated | Wall thickness in the map: real, one run | Wall thickness in the map: simulated, median |
|---|---|---|---|---|
| inside the maze | camera alone | 8 of 8 | 5.8 cm | 2.1 cm |
| inside the maze | camera + phone gyroscope | 8 of 8 | 4.4 cm | 1.7 cm |
| from outside into it | camera alone | **0 of 8** | could not be measured | 6.3 cm (4 of 8 runs could not be measured) |
| from outside into it | camera + phone gyroscope | 8 of 8 | 5.6 cm | 1.7 cm |

- The noise is not what makes the camera alone fail: without any depth noise it is 0 of 8 as well.
- The simulation is easier than reality: its walls come out less than half as thick. There is no true pose for the real runs, so they have no success count.

## Layout

```
include/realsense_srf/  hardware/realsense_base_hardware.hpp  hardware/realsense_hardware.hpp  devices/sensor/realsense_sensor.hpp  frame_encode.hpp  align_depth.hpp
                        depth_processing.hpp  point_cloud.hpp  nodes/realsense_node.hpp  nodes/depth_processor_node.hpp
src/                    hardware/realsense_hardware.cpp  hardware/realsense_link.cpp (librealsense)  devices/sensor/realsense_sensor.cpp  frame_encode.cpp  align_depth.cpp  depth_processing.cpp  point_cloud.cpp
                        nodes/realsense_node.cpp  nodes/depth_processor_node.cpp
docs/                   architecture.md
tests/                  test_realsense_hardware.cpp (against a fake camera)  test_align_depth.cpp  test_depth_processing.cpp  test_depth_processor_node.cpp  test_point_cloud.cpp  test_realsense_node.cpp
simulator/                    simulated RealSense for srf-simulator: include/realsense_srf/simulator/ src/ qt/ (its panel) tests/ — see "Simulator"
viz/                    viewer plugins: core/ (shared) qt/ tui/ web/ tests/ — see "Viewer plugins"
```

## License

MIT — see [LICENSE](LICENSE).

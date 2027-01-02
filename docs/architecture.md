English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: `RealSenseNode` runs one camera: `RealSenseHardware` keeps the newest color and depth frame and looks for the camera by itself after an unplug, `RealSenseSensor` publishes them. `DepthProcessorNode` is a second, optional node that only reads topics and TF. Parameters and topics are in the [README](../README.md).

## Parts

```mermaid
flowchart LR
    CAM["D400 camera"] --> LINK
    subgraph N["RealSenseNode"]
        LINK["RealSenseLink<br/>librealsense"] --> DEV["RealSenseHardware<br/>newest frame"]
        DEV --> SEN["RealSenseSensor"]
        SEN --> IMG["color and<br/>depth images"]
        IMG --> CLD["camera_info,<br/>point cloud"]
    end
    IMG --> DP["DepthProcessorNode"]
    TF["TF"] --> CLD
    TF --> DP
    DP --> OUT["processed depth,<br/>fitted camera frame"]
```

| Part | Code | What it does |
|---|---|---|
| link | `src/hardware/realsense_link.hpp` · `.cpp` | Everything asked of librealsense: list, open, poll. Decimates, encodes JPEG. The tests put a fake camera here |
| device | `RealSenseHardware` | Finds, opens and reads the camera, holds the newest frame of each stream, opens it again after a loss |
| interface | `RealSenseBaseHardware` | What the sensor talks to; `realsense_srf::simulator::SimulatedRealSenseHardware` implements it too |
| sensor | `RealSenseSensor` | Takes new frames and publishes them, counts fps, publishes `diagnostics` once a second |
| node | `RealSenseNode` | Parameters; subscribes to its own images and adds `camera_info` and the point cloud |
| depth processing | `DepthProcessorNode`, `process_depth()` | mask → range → floor fit → body → fill gaps → align to color |

## Threads

| Thread | Runs | Notes |
|---|---|---|
| device worker | `RealSenseHardware::Impl::work` | One per `start()`. Asks librealsense for frames without waiting, every 5 ms while there are none |
| librealsense's own | inside the SDK | Fills the frame queue; reports a change on USB |
| sensor loop | `context.devices()` → `RealSenseSensor::read` | One thread for all sensors of the app, every `period`. With simulated time there is no such thread: the thread that moves the time calls it |
| node callbacks | the strand of each node | Image subscriptions → `camera_info`, parameters, the diagnostics timer of `DepthProcessorNode` |
| point cloud | `RealSenseNode::point_cloud_loop` | Newest depth image, color image within 0.02 s of it |
| depth processing | `DepthProcessorNode::loop` | Newest depth image; older ones are skipped when it falls behind |

`stop()` waits at most 1.5 s for the device worker. librealsense cannot be interrupted while it opens a camera: then the worker ends by itself, and until it has closed the camera no other `RealSenseHardware` of the process takes that one.

## Flow

A frame, and an unplug:

```mermaid
sequenceDiagram
    participant C as camera
    participant D as RealSenseHardware
    participant S as RealSenseSensor
    participant N as RealSenseNode
    participant P as DepthProcessorNode
    C->>D: color and depth
    Note over D: keeps only the newest
    S->>D: take_color, take_depth
    S->>N: image_raw, image_rect_raw
    N->>N: camera_info, same stamp
    S->>P: image_rect_raw
    alt TF at that stamp is there
        N->>N: point cloud, if switched on
        P->>P: fitted camera frame on TF,<br/>processed depth, /pose
    else no TF yet
        Note over N,P: that frame gives no cloud<br/>and no processed depth
    end
    C--xD: unplugged, or no frame for 2 s
    Note over D: drops the held frames
    S->>S: diagnostics: disconnected
    loop every second until stop()
        D->>C: look for the same camera,<br/>after 10 s any free one
    end
    C->>D: frames again, calibration read again
    S->>S: diagnostics: streaming (reconnected: 1)
```

- Depth is published when at least 3/4 of `depth_period` has passed, so jitter of the loop does not skip a frame.
- The floor fit needs at least 200 depth pixels within 6 cm of the expected floor, at least half of them on one plane, and a correction of at most 5° and 4 cm. Otherwise the camera pose of the TF is kept and `fitted` is false.
- When stamps jump back by more than 5 s (simulator reset, looping bag), both nodes start over.

## States

The node itself is a `LifecycleNode`: `active` from the first frame on, `inactive` while none come (unplugged, or it stopped sending: opening it again is not enough), and `inactive` for as long as a person switched it off. The camera has its own states, `RealSenseState`, as `diagnostics` reports it:

```mermaid
stateDiagram-v2
    [*] --> Starting: start()
    Starting --> Streaming: first frame
    Streaming --> Lost: unplugged, or no frame for 2 s
    Lost --> Streaming: frames again
    Starting --> Stopped: stop()
    Streaming --> Stopped: stop()
    Lost --> Stopped: stop()
    Stopped --> Starting: start()
```

A camera that cannot be opened stays in Starting and is tried again every second. A device stopped while Lost is Lost again after `start()`, until a frame comes. `Unknown` is for a `RealSenseBaseHardware` that does not report a state (a simulator): then `running` and the age of the frames decide.

## Messages

This repository defines no message. It uses `sensor_msgs/Image`, `CameraInfo` and `PointCloud2`, `diagnostic_msgs/DiagnosticArray`, `tf2_msgs/TFMessage` and `std_msgs/String` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`), which have the fields of the ROS 2 messages.

The `String` is `OUTPUT_TOPIC/pose` of `DepthProcessorNode`, one JSON object per processed frame:

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `stamp` | number | s | capture time of the depth image |
| `frame` | string | | `output_frame` |
| `steps` | object | | `mask`, `range_filter`, `floor_fit`, `body_filter`, `fill_holes`: true = this step ran |
| `floor_fit` · `fitted` | bool | | the floor fit is on · it was applied to this frame |
| `angle_deg` · `dz_cm` | number | ° · cm | correction applied to the camera pose |
| `fill` · `filled` | bool · number | | gap filling is on · pixels filled |
| `base_from_camera` | object | m | corrected pose of the color camera in `base_frame`: `t` [x, y, z], `q` [x, y, z, w] |

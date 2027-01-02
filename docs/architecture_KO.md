[English](architecture.md) · 한국어

# 구조

> **요약**: `RealSenseNode` 가 카메라 하나를 돌린다. `RealSenseHardware` 는 가장 새 color 와 depth 프레임을 갖고 있고, 뽑힌 뒤에는 스스로 카메라를 찾는다. `RealSenseSensor` 는 그것을 낸다. `DepthProcessorNode` 는 없어도 되는 둘째 노드로, 토픽과 TF 만 읽는다. 파라미터와 토픽은 [README](../README_KO.md) 에 있다.

## 부분

```mermaid
flowchart LR
    CAM["D400 카메라"] --> LINK
    subgraph N["RealSenseNode"]
        LINK["RealSenseLink<br/>librealsense"] --> DEV["RealSenseHardware<br/>가장 새 프레임"]
        DEV --> SEN["RealSenseSensor"]
        SEN --> IMG["color ·<br/>depth 영상"]
        IMG --> CLD["camera_info,<br/>점구름"]
    end
    IMG --> DP["DepthProcessorNode"]
    TF["TF"] --> CLD
    TF --> DP
    DP --> OUT["처리한 depth,<br/>맞춘 카메라 프레임"]
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 링크 | `src/hardware/realsense_link.hpp` · `.cpp` | librealsense 에 시키는 일 전부: 목록, 열기, 읽기. 화소를 솎고 JPEG 로 바꾼다. 시험은 여기에 가짜 카메라를 끼운다 |
| 장치 | `RealSenseHardware` | 카메라를 찾아 열고 읽는다. 스트림마다 가장 새 프레임을 갖고 있고, 놓치면 다시 연다 |
| 인터페이스 | `RealSenseBaseHardware` | 센서가 말을 거는 상대. `realsense_srf::simulator::SimulatedRealSenseHardware` 도 이것을 구현한다 |
| 센서 | `RealSenseSensor` | 새 프레임을 가져와 내고, fps 를 세고, 1 초에 한 번 `diagnostics` 를 낸다 |
| 노드 | `RealSenseNode` | 파라미터. 자기 영상을 구독해 `camera_info` 와 점구름을 더한다 |
| depth 처리 | `DepthProcessorNode`, `process_depth()` | 가리기 → 거리 → 바닥 맞추기 → 몸 → 빈틈 메우기 → color 에 맞추기 |

## 스레드

| 스레드 | 도는 것 | 참고 |
|---|---|---|
| 장치 워커 | `RealSenseHardware::Impl::work` | `start()` 마다 하나. 기다리지 않고 librealsense 에 프레임을 묻는다. 없는 동안은 5 ms 마다 |
| librealsense 의 것 | SDK 안 | 프레임 큐를 채우고 USB 의 변화를 알린다 |
| 센서 루프 | `context.devices()` → `RealSenseSensor::read` | 앱의 모든 센서에 스레드 하나, `period` 마다. 시뮬레이션 시각에서는 이 스레드가 없다: 시각을 움직이는 스레드가 부른다 |
| 노드 콜백 | 노드마다의 strand | 영상 구독 → `camera_info`, 파라미터, `DepthProcessorNode` 의 진단 타이머 |
| 점구름 | `RealSenseNode::point_cloud_loop` | 가장 새 depth 영상과, 거기서 0.02 초 안의 color 영상 |
| depth 처리 | `DepthProcessorNode::loop` | 가장 새 depth 영상. 밀리면 오래된 것은 건너뛴다 |

`stop()` 은 장치 워커를 최대 1.5 초 기다린다. librealsense 는 카메라를 여는 동안 끊을 수 없다: 그때 워커는 나중에 스스로 끝나고, 카메라를 닫을 때까지 이 프로세스의 다른 `RealSenseHardware` 는 그 카메라를 잡지 않는다.

## 흐름

프레임 하나와, 뽑혔을 때:

```mermaid
sequenceDiagram
    participant C as 카메라
    participant D as RealSenseHardware
    participant S as RealSenseSensor
    participant N as RealSenseNode
    participant P as DepthProcessorNode
    C->>D: color 와 depth
    Note over D: 가장 새것만 갖는다
    S->>D: take_color, take_depth
    S->>N: image_raw, image_rect_raw
    N->>N: camera_info, 같은 스탬프
    S->>P: image_rect_raw
    alt 그 스탬프의 TF 가 있음
        N->>N: 켜져 있으면 점구름
        P->>P: 맞춘 카메라 프레임을 TF 로,<br/>처리한 depth, /pose
    else TF 가 아직 없음
        Note over N,P: 그 프레임은 점구름도<br/>처리한 depth 도 없다
    end
    C--xD: 뽑힘, 또는 2 초 동안 프레임 없음
    Note over D: 갖고 있던 프레임을 버린다
    S->>S: diagnostics: disconnected
    loop stop() 까지 1 초마다
        D->>C: 같은 카메라를 찾고,<br/>10 초 뒤에는 비어 있는 아무것이나
    end
    C->>D: 다시 프레임, 보정값도 다시 읽기
    S->>S: diagnostics: streaming (reconnected: 1)
```

- depth 는 `depth_period` 의 3/4 이상이 지났으면 낸다. 그래서 루프가 조금 흔들려도 프레임을 건너뛰지 않는다.
- 바닥 맞추기에는 있어야 할 바닥에서 6 cm 안의 depth 화소가 200 개 이상 있고, 그 절반 이상이 한 평면에 있으며, 고칠 양이 최대 5° 와 4 cm 여야 한다. 아니면 TF 의 카메라 자세를 그대로 쓰고 `fitted` 는 false 다.
- 스탬프가 5 초 넘게 뒤로 가면 (시뮬레이터 초기화, 되풀이되는 bag) 두 노드 모두 처음부터 다시 시작한다.

## 상태

노드는 `LifecycleNode` 다: 첫 프레임이 오면 `active`, 안 오면 (뽑혔거나 더 보내지 않는다. 다시 연 것만으로는 아니다) `inactive`, 사람이 끄면 켤 때까지 `inactive`. 카메라에는 따로 상태가 있다. `diagnostics` 가 알리는 `RealSenseState`:

```mermaid
stateDiagram-v2
    [*] --> Starting: start()
    Starting --> Streaming: 첫 프레임
    Streaming --> Lost: 뽑힘, 또는 2 초 동안 프레임 없음
    Lost --> Streaming: 다시 프레임
    Starting --> Stopped: stop()
    Streaming --> Stopped: stop()
    Lost --> Stopped: stop()
    Stopped --> Starting: start()
```

열 수 없는 카메라는 Starting 에 머물고 1 초마다 다시 해 본다. Lost 일 때 멈춘 장치는 `start()` 뒤에도 프레임이 올 때까지 Lost 다. `Unknown` 은 상태를 알려 주지 않는 `RealSenseBaseHardware` (시뮬레이터) 의 것이다: 그때는 `running` 과 프레임의 나이로 정한다.

## 메시지

이 저장소는 메시지를 정의하지 않는다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 의 `sensor_msgs/Image`, `CameraInfo`, `PointCloud2`, `diagnostic_msgs/DiagnosticArray`, `tf2_msgs/TFMessage`, `std_msgs/String` (`srf_engine/msgs.hpp`) 을 쓰고, 필드는 ROS 2 메시지와 같다.

`String` 은 `DepthProcessorNode` 의 `OUTPUT_TOPIC/pose` 이고, 처리한 프레임마다 JSON 객체 하나다:

| 칸 | 타입 | 단위 | 뜻 |
|---|---|---|---|
| `stamp` | number | 초 | depth 영상을 찍은 시각 |
| `frame` | string | | `output_frame` |
| `steps` | object | | `mask`, `range_filter`, `floor_fit`, `body_filter`, `fill_holes`: true = 이 단계를 했다 |
| `floor_fit` · `fitted` | bool | | 바닥 맞추기가 켜져 있나 · 이 프레임에 적용했나 |
| `angle_deg` · `dz_cm` | number | ° · cm | 카메라 자세를 고친 양 |
| `fill` · `filled` | bool · number | | 빈틈 메우기가 켜져 있나 · 메운 화소 수 |
| `base_from_camera` | object | m | `base_frame` 에서 본 color 카메라의 고친 자세: `t` [x, y, z], `q` [x, y, z, w] |

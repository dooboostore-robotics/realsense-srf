[English](README.md) · 한국어

# realsense-srf

ROS 2 스타일의 C++ 로보틱스 프레임워크 [srf](https://github.com/dooboostore-robotics/srf) 용 Intel **RealSense D400** depth 카메라 드라이버입니다. D435 로 개발하고 테스트했습니다.

| 계층 | 클래스 / 헤더 | 하는 일 |
|---|---|---|
| **Node** | `realsense_srf::RealSenseNode` | **직접 만드는 건 이것 하나뿐입니다.** 카메라를 시작하고, 아래의 sensor 를 만들어 `context.sensors()` 에 등록하며, 소멸될 때 등록을 해제합니다. srf parameter 로 설정합니다. |
| Device | `realsense_srf::RealSenseDevice` | librealsense2 로 color + depth 를 스트리밍합니다. 작업 스레드가 color 를 decimation 하고 JPEG 로 인코딩하며, depth 는 16UC1 mm 원본 그대로 두고, 각각 최신 프레임 하나만 들고 있습니다. |
| Device interface | `realsense_srf::RealSenseCamera` | sensor node 가 대화하는 상대입니다. 이걸 구현하면 시뮬레이터 대역을 끼울 수 있습니다. |
| Sensor node | `realsense_srf::RealSenseSensor` | color 와 depth `srf_engine::msgs::Image` topic, 그리고 1초마다 `DiagnosticArray` 를 publish 하는 `srf_engine::sensor::Sensor`. |
| 프레임 헬퍼 | `frame_encode.hpp` | JPEG 인코딩 (libjpeg), RGB 는 최근접 이웃 decimation, Z16 은 가운뎃값 decimation (빈 화소는 빼고, 앞뒤 두 면을 섞지 않는다). |
| Depth 헬퍼 | `align_depth.hpp` | 헤더 전용: depth 를 color 카메라로 재투영 (`align_depth_to_color`) 하고 D435 스테레오 그림자를 모델링 (`stereo_shadow`) 합니다. 단위 테스트가 있습니다. |
| Depth 처리 | `realsense_srf::DepthProcessorNode`, `depth_processing.hpp` | 선택적인 두 번째 node: 로봇 자기 픽셀을 마스킹하고, 거리를 제한하고, 바닥을 맞춰 카메라 자세를 보정하고, 로봇 몸체를 지우고, 작은 빈틈을 메우고, depth 를 color 에 정렬합니다 — 각 단계는 실행 중에 켜고 끌 수 있는 parameter 입니다. [Depth 처리](#depth-처리) 참고. |

interface, node, 헬퍼는 librealsense2 없이도 빌드되므로 시뮬레이터가 재사용할 수 있습니다. SDK 가 필요한 건 `RealSenseDevice` 뿐입니다.

## Topic

| Topic (기본값) | 타입 | Frame | 비고 |
|---|---|---|---|
| `camera/color/image_raw` | `Image` (`jpeg`, 또는 `rgb8`/`bgr8`) | `camera_color_optical_frame` | 새 프레임마다 |
| `camera/depth/image_rect_raw` | `Image` (`16UC1`, mm) | `camera_depth_optical_frame` | 최대 `depth_period` s 마다 |
| `camera/color/camera_info` · `camera/depth/camera_info` | `CameraInfo` | 그 영상과 같음 | 영상마다, 같은 시각: 그 영상의 렌즈 (장치의 공장 보정값, 없으면 아래 화각). 스위치: `enable_color_info` · `enable_depth_info` |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: 시리얼 번호, 펌웨어, 프레임 수, fps, 프레임 경과 시간, topic |

이미지에는 촬영 시각이 들어 있어서 (시스템 시간. 카메라가 제공하면 librealsense global time) 그 순간의 TF 와 맞춰 볼 수 있습니다. 모든 이름은 `RealSenseSensor` 생성자 인자입니다.

## Depth 처리

로봇의 손목이나 몸체에 단 depth 카메라는 매번 같은 문제에 부딪힙니다: 자기 그리퍼와 몸체가 보이고, 마운트 위치가 도면과 정확히 같은 경우가 없으며 (roll 이 1° 만 틀어져도 바닥 한쪽이 2–3 cm 올라가 물체처럼 보입니다), 투명하거나 반짝이는 물체는 조각조각 돌아옵니다. `DepthProcessorNode` 는 이 문제들을 topic 단계에서 한 번에 해결해서, 모든 소비자 — 검출기, grasp planner, 뷰어 — 가 같은 프레임을 같은 방식으로 보게 합니다:

```
camera/depth/image_rect_raw ─► mask ─► range ─► floor fit ─► body ─► fill gaps ─► align to color ─► camera/depth/image_rect_raw/process
                                                    └─► TF base_link → camera_color_optical_frame_fitted   (+ …/process/pose JSON per frame)
```

```cpp
#include "realsense_srf/nodes/depth_processor_node.hpp"

realsense_srf::DepthProcessorNode depth(context, "depth_processor", {
    {"floor_fit", true}, {"floor_z", -0.01},                                   // base_link 는 바닥에서 1 cm 위
    {"body_filter", true}, {"body_box", std::vector<double>{-0.22, 0.09, 0.16}},  // base_link 기준 x_min, x_max, |y|
});
// 실행 중 모양이 바뀌는 로봇 고유 픽셀 (예: 그리퍼): 프레임마다 넘겨 준다
depth.set_mask_provider([&](const srf_tf::Buffer& tf, double stamp) { return my_gripper_polygons(tf, stamp); });
```

| Parameter (기본값) | 단계 |
|---|---|
| `mask` (true) | `set_mask_provider` 가 준 다각형을 지움 (depth 이미지, 0–1000 좌표) |
| `range_filter` (true), `max_range_m` (3.0) | 범위 밖의 depth 를 지움 |
| `floor_fit` (false), `floor_z` (-0.01) | ±6 cm 안에서 RANSAC 으로 바닥 평면을 찾아 카메라 자세를 보정. 보정량이 5° 나 4 cm 를 넘으면 건너뜀 |
| `body_filter` (false), `body_box` ([]) | `base_frame` 의 `[x_min, x_max, |y|]` 안에 있는 점을 지움 |
| `fill_holes` (true), `fill_max_gap_px` (4), `fill_max_depth_diff_m` (0.03) | 양 끝의 차이가 3 cm 이내인 최대 4 px 의 빈 구간을 메움 — 한 물체의 조각은 잇고, 물체와 바닥 사이 틈은 남김 |
| `diagnostics_period` (1.0), `data_timeout` (2.0) | diagnostics 발행 주기 [s], 처리 결과가 이보다 오래되면 stale |
| `color_hfov_deg` (70.36), `depth_hfov_deg` (89.90), `depth_vfov_deg` (58.63) | 카메라 모델 (주점은 이미지 중앙. D435, 640×360 기준) |
| topic 과 frame | `color_topic`, `depth_topic`, `output_topic`, `output_frame`, `base_frame`, `color_frame`, `depth_frame` (읽기 전용) |

모든 단계가 node parameter 라서 실행 중에 바꿀 수 있습니다 (parameter service, `srf param set`, 또는 RealSense 뷰어 패널). node 는 `"RealSense depth processing"` diagnostics 상태도 publish 합니다. topic 과 TF 만 읽으므로 실제 카메라, 시뮬레이터 대역, 재생한 bag 어디서나 똑같이 동작합니다. 그 뒤에 있는 함수들 (`process_depth`, `fit_floor`, `fill_depth_gaps`) 은 순수 함수라 node 없이도 쓸 수 있습니다.

## 시작하기

블록을 순서대로 복사해 실행하세요. 각 블록은 macOS 와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 확인했습니다 — 카메라는 없어도 됩니다.

### 1. 준비물

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd (srf-engine 용), libjpeg. [librealsense2](https://github.com/IntelRealSense/librealsense) 는 선택입니다: 실제 카메라 device (`realsense_srf::device`) 만 이것이 필요하고, 없어도 node, depth 처리, 테스트를 포함한 나머지는 모두 빌드됩니다.

**macOS** — Xcode Command Line Tools (컴파일러, git, zlib) 와 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd jpeg-turbo
```

선택, 실제 D435 용: `brew install librealsense`.

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libjpeg-dev
```

선택, 실제 D435 용: Intel apt 저장소의 `librealsense2-dev` — [librealsense Linux 설치 가이드](https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md) 참고. 아래 단계는 이것 없이 실행했습니다.

macOS 에서는 Apple Clang 21 (Xcode 27) + CMake 3.28, Ubuntu 24.04 에서는 GCC 13 + CMake 3.28, Ubuntu 26.04 에서는 GCC 15 + CMake 4.2 로 테스트했습니다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/realsense-srf.git && cd realsense-srf
```

### 3. 구성 (configure)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 드라이버는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 이 필요합니다. 이 저장소 옆에 체크아웃이 있으면 (`../srf-engine`, 또는 `-DSRF_ENGINE_DIR=/path`) 그걸 쓰고, 없으면 첫 configure 때 GitHub 에서 받아오므로 (`-DSRF_ENGINE_GIT_TAG=main`) 네트워크 연결이 필요합니다. configure 는 `realsense_srf: device enabled (librealsense2)` 또는 `librealsense2 not found — device disabled (interface and node still build)` 를 출력합니다. 빌드를 빠르게 하려면 `-G Ninja` 를 붙이세요 (`brew install ninja` / `sudo apt install ninja-build`).

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1` 이 나와야 합니다 (`realsense_srf_tests`: depth→color 정렬, 스테레오 그림자, 바닥 맞추기, 빈틈 메우기, depth processor node).

### 6. 실행해 보기

```bash
SRF_TEST_FILTER=depth_processor ./build/realsense_srf_tests
```

`DepthProcessorNode` 를 합성 depth·color 프레임과 TF 트리로 로봇에서와 같은 방식으로 돌리고, 처리된 depth 이미지와 자세 보고를 확인합니다. `[ OK ] depth_processor_node_publishes_processed_depth` 와 `all tests passed (1 ran)` 이 나와야 합니다. librealsense2 를 설치하고 D435 를 꽂았다면, [srf 프로젝트에서 사용하기](#srf-프로젝트에서-사용하기)에 나온 대로 `RealSenseDevice` 로 `RealSenseNode` 를 만드세요.

### 7. 내 프로젝트에서 사용하기

CMake FetchContent 를 쓰면 손으로 clone 할 것이 없습니다 (프로젝트에 이미 `srf_engine::srf_engine` 이 없으면 srf-engine 도 함께 받아옵니다):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(realsense_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/realsense-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(realsense_srf)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
if(TARGET realsense_srf::device)              # librealsense2 를 찾았을 때
  target_link_libraries(my_robot PRIVATE realsense_srf::device)
  target_compile_definitions(my_robot PRIVATE MY_ROBOT_HAS_REALSENSE=1)
endif()
```

또는 `libs/` 아래 git submodule 로 넣을 수도 있습니다 ([srf-examples](https://github.com/dooboostore-robotics/srf-examples) 가 쓰는 방식). engine 을 먼저 넣으세요:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/realsense-srf.git libs/realsense-srf
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/realsense-srf)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
```

`GIT_TAG main` 은 최신 커밋을 따라갑니다. 재현 가능한 빌드가 필요하면 커밋 해시로 고정하세요. node 를 만드는 코드는 다음 섹션에 있습니다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake 가 너무 오래됐습니다 (Ubuntu 22.04 기본은 3.22). [Kitware APT 저장소](https://apt.kitware.com/)나 `pip install cmake` 로 새 버전을 설치하세요.
- **첫 configure 가 `srf_engine` 에서 멈추거나 실패함** — GitHub 에서 srf-engine 을 clone 하는 중입니다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone 한 뒤 (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure 하세요.
- **`Could NOT find JPEG`** — `jpeg-turbo` (macOS) / `libjpeg-dev` (Ubuntu) 를 설치하세요. Homebrew 가 아닌 CMake 를 쓴다면 `-DCMAKE_PREFIX_PATH="$(brew --prefix jpeg-turbo)"` 도 넘기세요.
- **`librealsense2 not found — device disabled`** — SDK 가 없으면 정상입니다. CMake 와 pkg-config 가 찾지 않는 곳에 설치돼 있다면 `-DREALSENSE_SRF_LIBREALSENSE_ROOT=/path/to/prefix` 를 넘기세요.
- **카메라가 시작되지 않음 (까닭은 로그와 `diagnostics` 에)** — 대개 요청한 스트림 크기/주기를 카메라나 USB 2 연결이 지원하지 않는 것입니다. `RealSenseDevice::Options` 를 바꾸세요 (아래 참고). 드라이버는 1초마다 다시 시도합니다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure 하거나 `build/` 를 지우세요.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile 생성기에서 숫자 없이 `-j` 를 쓰면 모든 컴파일 작업을 한꺼번에 시작합니다. 그래서 여기 빌드 명령은 `-j 4` 로 적혀 있습니다. 코어와 RAM 이 더 많으면 숫자를 올리거나 (작업당 약 1 GB), 알아서 적당한 수를 고르는 `-G Ninja` 로 configure 하세요.

## srf 프로젝트에서 사용하기

[시작하기 › 7](#7-내-프로젝트에서-사용하기) 처럼 라이브러리를 빌드에 추가한 뒤 node 를 만듭니다:

```cpp
#include "realsense_srf/realsense_device.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"

realsense_srf::RealSenseDevice::Options options;   // device 기본값은 아래 참고
realsense_srf::RealSenseNode camera(context, std::make_unique<realsense_srf::RealSenseDevice>(options));
// ...다른 node 들을 만든 뒤, 하드웨어 루프를 한 번 시작:
context.sensors().start();
```

이게 전부입니다: node 가 위의 topic 들을 publish 합니다. 이름과 주기는 srf parameter 로 바꿉니다 (생성자의 두 번째, 세 번째 인자가 node 이름과 parameter 맵입니다):

| Parameter | 기본값 |
|---|---|
| `color_topic` / `depth_topic` | `camera/color/image_raw` / `camera/depth/image_rect_raw` (읽기 전용) |
| `color_frame` / `depth_frame` | `camera_color_optical_frame` / `camera_depth_optical_frame` (읽기 전용) |
| `diagnostics_topic` | `diagnostics` (읽기 전용) |
| `period` | `1/30` s — 새 프레임을 가져오는 간격 |
| `depth_period` | `0.2` s — depth publish 간격 |
| `enable_color` / `enable_depth` | `true` — 끈 stream 은 가져오지도 발행하지도 않음 (실행 중 변경) |
| `enable_color_info` / `enable_depth_info` | `true` — 영상 옆의 `camera_info` (실행 중 변경) |
| `pointcloud` | `false` — 색 입힌 point cloud 발행 (실행 중 변경) |
| `pointcloud_topic` | `camera/depth/color/points` |
| `mask_shadow` | `0.0` — 로봇 가림 영역 왼쪽으로 더 가릴 폭 (컬러 영상 폭 비율). 가까운 그리퍼의 D435 스테레오 그림자가 가끔 너무 가까운 깊이로 잘못 재진다 (실행 중 변경) |
| `pointcloud.allow_no_texture_points` | `false` — ROS realsense2_camera 와 같습니다: `true` 면 color 영상 밖의 depth 점 (depth 는 90°, color 는 70° 를 봅니다) 도 rgb 0 으로 남깁니다. 받는 쪽은 그 rgb 를 검정으로 읽으면 안 됩니다 (실행 중 변경) |
| `pointcloud_period` | `0.0` s — 구름 사이 최소 간격 (0 = 뎁스 장마다). 한 장의 해상도는 그대로 (실행 중 변경) |
| `color_hfov_deg` / `depth_hfov_deg` / `depth_vfov_deg` | `70.36` / `89.90` / `58.63` — point cloud 의 카메라 모델 (1 < 값 < 179) |

### Point cloud

`pointcloud` 를 켜면 `RealSenseNode` 가 자기 color · depth topic 을 읽어 `sensor_msgs/PointCloud2` (`x y z rgb`, FLOAT32, `point_step` 16, frame = depth optical, stamp = depth 촬영 시각) 를 냅니다. 동작과 한계:

- 점 수는 발행된 depth image 해상도를 따릅니다. 기본 `depth_decimation = 4` 면 160×120 (최대 19200 점) 입니다. 더 촘촘하게 하려면 `RealSenseDevice::Options::depth_decimation` 을 낮추세요.
- depth 와 color 는 stamp 가 0.02 s 이내인 쌍만 씁니다. 그 시각의 `color_frame` ← `depth_frame` TF 가 있어야 합니다.
- color image 밖에 떨어지는 점, color 렌즈에서 더 가까운 것에 가려진 점 (1 cm + 거리의 2 % 여유), `set_mask_provider` 가 준 polygon (color image, 0–1000 좌표) 에 걸리는 점은 버립니다.
- 입력 stamp 가 5 s 넘게 뒤로 가면 (시뮬레이터 리셋, bag 반복) 처음부터 다시 처리합니다.

### `RealSenseDevice::Options`

| 필드 | 기본값 | 의미 |
|---|---|---|
| `width`, `height` | `640`, `480` | depth 스트림 크기. |
| `color_width`, `color_height` | `320`, `240` | color 스트림 크기 (publish 크기 그대로 촬영. 추가 리사이즈 없음). |
| `fps` | `15` | 두 스트림 공통 주기. |
| `color_encoding` | `jpeg` | `jpeg`, 또는 `rgb8`: 카메라가 준 색 그대로, 손실 없는 기록용 (848×480 · 30 fps = 37 MB/s). |
| `jpeg_quality` | `70` | color JPEG 품질. |
| `color_decimation` | `1` | 추가 color decimation 배수. |
| `depth_decimation` | `4` | depth decimation 배수 (640×480 → 160×120). |
| `enable_color`, `enable_depth` | `true` | 스트림 끄기. |
| `serial` | `""` | 시리얼 번호로 장치 선택. 비우면 이 프로세스의 다른 `RealSenseDevice` 가 안 쓰는 첫 번째 장치. |

### 뽑았다 다시 꽂기

`RealSenseDevice` 는 카메라를 스스로 다시 엽니다. 앱은 할 일이 없습니다. 켤 때 카메라가 없거나, 켜지지 않거나, 뽑히거나, 2초 동안 아무것도 안 오면 `stop()` 할 때까지 1초마다 찾습니다:

- `serial` 이 있으면 그 카메라만 씁니다. 없으면 쓰던 카메라를 기다리고, 10초가 지나면 이 프로세스의 다른 `RealSenseDevice` 가 안 쓰는 아무 카메라나 씁니다.
- 옛 영상은 내지 않고, 프레임 수는 이어서 세며, 시각은 뒤로 가지 않습니다 (컴퓨터 시계를 5초 넘게 뒤로 맞춘 때만 빼고). 보정값은 다시 읽고, `RealSenseNode` 는 다음 영상부터 새 값을 씁니다.
- `stop()` 과 `disconnect()` 는 찾는 것도 멈추며, librealsense 가 카메라를 여는 중이어도 2초 안에 돌아옵니다. 그 스레드는 혼자 끝나고, 다음 `start()` 는 그것이 끝나면 카메라를 얻습니다.
- `start()` 는 첫 시도가 끝나면 돌아오므로, 카메라가 있으면 바로 `calibration()` 을 읽을 수 있습니다.

지금 어떤지는 `diagnostics` (모든 뷰어의 상태 줄) 에 나오고, 값에 `state`, `waiting` (프레임이 없는 지 몇 초), `reconnects`, `usb` 가 있습니다:

| `state` | 수준 | 메시지 |
|---|---|---|
| `starting` (켜는 중) | 경고 | `starting`, 또는 `starting - looking for it (12 s): no camera on USB - plug it in` |
| `streaming` (나옴) | 정상 | `streaming`, 다시 붙은 뒤에는 `streaming (reconnected: 2)` |
| `lost` (빠짐) | 오류 | `disconnected - looking for it (12 s): …` 와 까닭 |
| `stopped` (일부러 쉼) | 정상 | `stopped on purpose` |

USB 2 포트나 케이블이면 메시지 끝에 `USB 2: depth may not arrive, use a USB 3 port and cable` 이 붙습니다. 가짜 카메라로 시험했고, 진짜 카메라가 얼마나 빨리 돌아오는지는 아직 재지 않았습니다.

### CMake 옵션

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `REALSENSE_SRF_BUILD_DEVICE` | `ON` | librealsense2 를 찾으면 `realsense_srf::device` 를 빌드. |
| `REALSENSE_SRF_LIBREALSENSE_ROOT` | — | CMake 와 pkg-config 가 못 찾을 때 쓰는 librealsense2 설치 prefix. |
| `REALSENSE_SRF_BUILD_TESTS` | 최상위 프로젝트일 때 `ON` | 단위 테스트 빌드. |

`realsense_srf::device` 를 링크하는 실행 파일에는 librealsense2 로 가는 rpath 가 들어가므로 `LD_LIBRARY_PATH` 가 필요 없습니다.

## 현재 한계

- 스트림 프로파일은 설정한 그대로 요청합니다. 카메라가 그 크기/주기를 지원하지 않으면 시작이 실패하고 (로그에 남고 1초마다 다시 시도) 로봇은 카메라 없이 돌아갑니다. `realsense-ros` 처럼 가장 가까운 지원 프로파일로 대체하는 기능은 계획 중입니다.
- intrinsics 는 아직 publish 하지 않습니다. 소비자들 (그리고 `DepthProcessorNode`) 은 화각(field-of-view) 기반 카메라 모델을 씁니다. 장치에서 읽어 오는 기능은 계획 중입니다.

## 뷰어 플러그인

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 뷰어(Qt, 터미널, 웹)용 선택 패널로, `RealSenseSensor` 가 내는 카메라의 `diagnostics` 상태를 보여 줍니다: 레벨과 메시지, **color / depth fps 와 프레임 경과 시간**, 프레임 수, 시리얼 번호, 펌웨어, topic. 3초 동안 아무것도 오지 않으면 "no data" 로 표시합니다. 패널은 topic 만 읽고 장치에는 손대지 않으므로, 다른 머신의 뷰어에서도 동작합니다.

`DepthProcessorNode` 가 돌고 있으면, 웹 패널은 각 단계를 켜고 끄는 토글 (node 의 parameter, `params/set` 를 통해) 과 이번 프레임의 바닥 보정량, 메운 픽셀 수 (`<output_topic>/pose`, 플러그인이 전달함) 도 보여 줍니다.

web plugin 은 **RealSense Camera** 탭도 더합니다: color, depth (`DepthProcessorNode` 가 있으면 처리된 것), 색 입힌 point cloud (회전 · 이동 · 확대) 와 fps. 브라우저가 꺼 둔 topic 은 "off — click to turn on" 으로 표시되고, 누르면 다시 구독합니다.

| 뷰어 | 라이브러리 (`viz/`) | 뷰어 main 에서 등록 | Plugin id |
|---|---|---|---|
| Qt | `realsense_srf::viz_qt` (`viz/qt/realsense_srf_qt_plugin.hpp`) | `realsense_srf::viz::register_qt_plugin(registry);` | `realsense` (dock "RealSense") |
| 터미널 | `realsense_srf::viz_tui` (`viz/tui/realsense_plugin.hpp`) | `registry.add("realsense", [] { return std::make_unique<realsense_srf::viz::RealSenseTuiPlugin>(); });` | `realsense` (메인 메뉴 → "RealSense Camera" 화면) |
| 웹 | `realsense_srf::viz_web` (`viz/web/realsense_srf_web_plugin.hpp`) | `realsense_srf::viz::register_web_plugin(registry);` | `realsense` (tab "RealSense Camera", panel "RealSense") |

각 `register_*_plugin` 은 상태 이름을 선택 인자로 받습니다 — node 의 `diagnostics_name` 이며 기본값은 `"RealSense D435"` 입니다 (웹용은 `RealSenseWebOptions{status_name, depth_processor, processed_topic}` 를 받습니다). 웹 플러그인은 `srf_viz::web::VizWebPlugin` 입니다: `configure()` 가 이 저장소의 `viz/web/www` (`plugins/realsense.js` 가 들어 있음)를 gateway 의 정적 폴더에 추가하므로, 앱에 JS 를 복사할 필요가 없습니다.

각 라이브러리는 해당 srf-viz target (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`)이 있을 때만 빌드됩니다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되는데 srf-viz 는 이 드라이버를 추가하지 않으므로, 앱 뷰어가 직접 `viz/` 를 추가합니다 — 여러 번 추가해도 안전합니다:

```cmake
add_subdirectory(<path>/realsense-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_viz)
target_link_libraries(my_viz_web PRIVATE realsense_srf::viz_web)   # 또는 realsense_srf::viz_qt · realsense_srf::viz_tui
```

이 저장소의 `CMakeLists.txt` 도 마지막에 `add_subdirectory(viz)` 가 있어서, srf-viz 가 드라이버보다 먼저 추가돼 있으면 플러그인을 빌드합니다. 예: srf-examples 의 `recycling-ws/viz/web`, `default-ws/viz/web`, `default-ws/viz/qt`.

## 시뮬레이터

렌더러로 `realsense_srf::RealSenseCamera` 를 구현하고 (`RealSenseImage` 에 JPEG/RGB color 와 16UC1 depth 를 채우고, `stamp` 를 렌더 시각으로 설정), 그 참조를 같은 `RealSenseNode` 에 넘기세요 (`RealSenseNode node(context, my_sim_camera);` — 빌려 쓰는 것이지 소유하지 않음). `align_depth.hpp` 와 `stereo_shadow` 는 시뮬레이션 depth 를 D435 의 depth 처럼 보이게 만드는 데 도움이 됩니다.

`sim/` 에 srf-simulator 용으로 그런 카메라가 있습니다 (`realsense_srf::sim::SimulatedRealSense`). D435 의 depth 잡음은 손에 든 실물 D435 (848×480 을 2 로 솎음, 2026-12-22 · 23 녹화) 로 잰 값이고 `DepthModel::d435()` 에 있습니다. 필드를 0 으로 두면 그 효과가 꺼집니다:

| 필드 | 값 | 뜻 |
|---|---|---|
| `depth_sigma`, `noise_range` | 1 m 에서 1.7 mm, 2.8 m | 잔무늬가 있는 면 (바닥, 책상): σ = `depth_sigma` · z² · (1 + (z / `noise_range`)²), 1 m 에서 2 mm, 2 m 10 mm. 다음 줄 값을 넘지 않습니다 |
| `plain_sigma` | 1 m 에서 9.5 mm | 잔무늬가 없는 면 (칠한 벽): σ = `plain_sigma` · z², 2 m 에서 38 mm, 4 m 0.15 m. 어느 쪽인지는 렌더한 영상에서 읽습니다 |
| `correlation_width`, `correlation_height` | 21 × 15 px | 이웃 화소가 같은 오차를 나눠 가져, 가까운 점끼리 평균 내도 사라지지 않습니다 |
| `disparity_step` | 1/32 px | depth 가 계단으로 나옵니다 (4 m 에서 2.4 cm) |
| `edge_band`, `flying_ratio` | 3 px, 0.02 | depth 경계 옆의 값 없는 띠. 그중 조금만 사이 값을 갖습니다 |
| `hole_ratio` | 0.007 | 평평한 면에 난 작은 구멍의 비율 |
| `held_ratio`, `held_distance` | 0.2, 5 px | 잡음의 이만큼은 화면이 그만큼 움직일 때까지 장이 바뀌어도 남습니다 |
| `false_ratio`, `false_size` | 0.02, 7 px | `min_z` 보다 가까운 것과 그 가림 그림자에는 depth 가 없고, 잘못 짝지은 작은 덩어리만 이만큼 흩어집니다 (평균 넓이 `false_size`²). 덩어리마다 `min_z` 와 먼 곳 사이의 아무 depth 하나입니다 |
| `false_shadow_ratio` | 0.004 | 나머지 것들의 가림 그림자에서 같은 비율 |
| `false_held_ratio` | 0.4 | 덩어리의 이만큼은 장이 바뀌어도 남습니다 (화면이 `held_distance` 만큼 움직일 때까지) |

화소는 폭 848 스트림 기준이고 `depth_width` 에 맞춰 줄어듭니다. `SimulatedRealSenseOptions::exposure` (실내의 실물 D435 는 0.03 s) 는 카메라가 돌 때 color 영상을 번지게 하고, `auto_exposure_target` 은 밝기가 장면을 따라가게 합니다. 둘 다 기본은 꺼짐입니다. `calibration()` 은 영상을 그린 렌즈 그대로를 줍니다. `min_z` (14.2 cm) 는 640×360 스트림의 값입니다. 폭 848 스트림은 17 cm 보다 가까운 면을 잃으니, 그것을 흉내 낼 때는 `min_z = 0.169` 로 두세요. 어두운 면과 번들거리는 금속에 구멍이 더 나는 것 (재지 않았습니다) 과, 칠한 벽이 3 m 에서 더 흔들리는 것 (벽 하나에서 잰 값 0.11 m, 시뮬 0.07 m) 은 흉내 내지 않습니다.

## 디렉터리 구조

```
include/realsense_srf/  realsense_camera.hpp  realsense_device.hpp  realsense_sensor.hpp  frame_encode.hpp  align_depth.hpp
                        depth_processing.hpp  point_cloud.hpp  nodes/realsense_node.hpp  nodes/depth_processor_node.hpp
src/                    realsense_device.cpp  realsense_sensor.cpp  frame_encode.cpp  align_depth.cpp  depth_processing.cpp  point_cloud.cpp
                        nodes/realsense_node.cpp  nodes/depth_processor_node.cpp
tests/                  test_align_depth.cpp  test_depth_processing.cpp  test_depth_processor_node.cpp  test_point_cloud.cpp  test_realsense_node.cpp
viz/                    viewer plugins: qt/ tui/ web/ (+ web/www/plugins/realsense.js, realsense_camera.js) — see "Viewer plugins"
```

## 라이선스

MIT — [LICENSE](LICENSE) 참고.

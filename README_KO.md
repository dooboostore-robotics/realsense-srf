[English](README.md) · 한국어

# realsense-srf

**색과, 거기까지의 거리.** Intel RealSense D400 깊이 카메라의 드라이버다. D435로 개발하고 테스트했다. [소개 페이지](https://dooboostore-robotics.github.io/package/realsense-srf).

![왼쪽: 로봇 그리퍼가 보이는 방의 컬러 영상. 오른쪽: 같은 장면의 깊이](docs/images/front/hero.jpg)

*로봇 팔에 단 카메라가 본 색과 깊이. 파란 곳이 가깝다. 시뮬레이션.*

| 토픽 셋 | 깨끗한 깊이 | 틀린 만큼 적는다 |
|---|---|---|
| 컬러는 JPEG, 깊이는 밀리미터, 그리고 색 있는 점구름이다. 도는 중에 하나씩 켜고 끈다. | 따로 켜는 노드가 그리퍼와 로봇 몸을 빼고, 기울어진 설치를 바닥을 보고 바로잡는다. | 깊이가 얼마나 흔들리고 어디에 가짜 깊이가 생기는지 [잰 값](#잰-값)에 있다. |

## 해 보기: 카메라 없이

시험 프로그램이 지어낸 프레임을, 깊이를 다듬는 노드에 넣는다:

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

먼저 깔 것은 [시작하기](#시작하기)에 있다. 진짜 카메라가 있으면 [srf 프로젝트에서 사용하기](#srf-프로젝트에서-사용하기)로 간다.

## 무엇이 들어 있나

ROS 2 스타일의 C++ 로보틱스 프레임워크 [srf](https://github.com/dooboostore-robotics/srf) 용 Intel **RealSense D400** depth 카메라 드라이버다. D435 로 개발하고 테스트했다.

| 계층 | 클래스 / 헤더 | 하는 일 |
|---|---|---|
| **노드** | `realsense_srf::RealSenseNode` | **직접 만드는 건 이것 하나뿐이다.** 카메라를 시작하고, 아래의 센서를 만들어 `context.devices()` 에 등록하며, 소멸될 때 등록을 해제한다. srf 파라미터로 설정한다. |
| 장치 | `realsense_srf::RealSenseHardware` | librealsense2 로 color + depth 를 스트리밍한다. 작업 스레드가 color 를 decimation 하고 JPEG 로 인코딩하며, depth 는 16UC1 mm 원본 그대로 두고, 각각 최신 프레임 하나만 들고 있다. |
| 장치 인터페이스 | `realsense_srf::RealSenseBaseHardware` | 센서 노드가 대화하는 상대다. 이걸 구현하면 시뮬레이터 대역을 끼울 수 있다. |
| 센서 노드 | `realsense_srf::RealSenseSensor` | color 와 depth `srf_engine::msgs::Image` 토픽, 그리고 1초마다 `DiagnosticArray` 를 내는 `srf_engine::device::Sensor`. |
| 프레임 헬퍼 | `frame_encode.hpp` | JPEG 인코딩 (libjpeg), RGB 는 최근접 이웃 decimation, Z16 은 가운뎃값 decimation (빈 화소는 빼고, 앞뒤 두 면을 섞지 않는다). |
| Depth 헬퍼 | `align_depth.hpp` | 헤더 전용: depth 를 color 카메라로 재투영 (`align_depth_to_color`) 하고 D435 스테레오 그림자를 모델링 (`stereo_shadow`) 한다. 단위 테스트가 있다. |
| Depth 처리 | `realsense_srf::DepthProcessorNode`, `depth_processing.hpp` | 선택적인 두 번째 노드: 로봇 자기 픽셀을 마스킹하고, 거리를 제한하고, 바닥을 맞춰 카메라 자세를 보정하고, 로봇 몸체를 지우고, 작은 빈틈을 메우고, depth 를 color 에 정렬한다 — 각 단계는 실행 중에 켜고 끌 수 있는 파라미터다. [Depth 처리](#depth-처리) 참고. |

인터페이스, 노드, 헬퍼는 librealsense2 없이도 빌드되므로 시뮬레이터가 재사용할 수 있다. SDK 가 필요한 건 `RealSenseHardware` 뿐이다.

## 흐름

```mermaid
flowchart LR
    C["D400 카메라<br/>USB"] --> D["RealSenseHardware<br/>최신 프레임"]
    S["시뮬레이터"] -.-> N
    D --> N["RealSenseNode"]
    N -->|color · depth| P["DepthProcessorNode<br/>선택"]
    T["TF"] --> P
    P -->|depth/…/process| U["검출기<br/>잡기 계획"]
    N -->|영상 · 점구름<br/>camera_info| V["SLAM<br/>뷰어"]
```

짜임 · 스레드 · 프레임 하나가 토픽이 되기까지 · 뽑혔을 때: [architecture](docs/architecture_KO.md). 잰 depth 잡음과 가짜 depth: [잰 값](#잰-값).

## 토픽

| 토픽 (기본값) | 타입 | 프레임 | 비고 |
|---|---|---|---|
| `camera/color/image_raw` | `Image` (`jpeg`, 또는 `rgb8`/`bgr8`) | `camera_color_optical_frame` | 새 프레임마다 |
| `camera/depth/image_rect_raw` | `Image` (`16UC1`, mm) | `camera_depth_optical_frame` | 최대 `depth_period` s 마다 |
| `camera/color/camera_info` · `camera/depth/camera_info` | `CameraInfo` | 그 영상과 같음 | 영상마다, 같은 시각: 그 영상의 렌즈 (장치의 공장 보정값, 없으면 아래 화각). 스위치: `enable_color_info` · `enable_depth_info` |
| `camera/depth/color/points` | `PointCloud2` | `camera_depth_optical_frame` | `pointcloud` 를 켰을 때만. [Point cloud](#point-cloud) 참고 |
| `diagnostics` | `DiagnosticArray` | — | 1 Hz: 상태, 시리얼 번호, 펌웨어, 프레임 수, fps, 프레임 경과 시간, 토픽 |

이미지에는 촬영 시각이 들어 있어서 (시스템 시간. 카메라가 제공하면 librealsense global time) 그 순간의 TF 와 맞춰 볼 수 있다. 모든 이름은 [노드 파라미터](#srf-프로젝트에서-사용하기) 이다.

## Depth 처리

로봇의 손목이나 몸체에 단 depth 카메라는 매번 같은 문제에 부딪힌다: 자기 그리퍼와 몸체가 보이고, 마운트 위치가 도면과 정확히 같은 경우가 없으며 (roll 이 1° 만 틀어져도 바닥 한쪽이 2–3 cm 올라가 물체처럼 보인다), 투명하거나 반짝이는 물체는 조각조각 돌아온다. `DepthProcessorNode` 는 이 문제들을 토픽 단계에서 한 번에 해결해서, 모든 소비자 — 검출기, grasp planner, 뷰어 — 가 같은 프레임을 같은 방식으로 보게 한다:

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

| 파라미터 (기본값) | 단계 |
|---|---|
| `mask` (true) | `set_mask_provider` 가 준 다각형을 지움 (depth 이미지, 0–1000 좌표) |
| `range_filter` (true), `max_range_m` (3.0) | 범위 밖의 depth 를 지움 |
| `floor_fit` (false), `floor_z` (-0.01) | ±6 cm 안에서 RANSAC 으로 바닥 평면을 찾아 카메라 자세를 보정. 보정량이 5° 나 4 cm 를 넘으면 건너뜀 |
| `body_filter` (false), `body_box` ([]) | `base_frame` 의 `[x_min, x_max, |y|]` 안에 있는 점을 지움 |
| `fill_holes` (true), `fill_max_gap_px` (4), `fill_max_depth_diff_m` (0.03) | 양 끝의 차이가 3 cm 이내인 최대 4 px 의 빈 구간을 메움 — 한 물체의 조각은 잇고, 물체와 바닥 사이 틈은 남김 |
| `diagnostics_period` (1.0), `data_timeout` (2.0) | diagnostics 발행 주기 [s], 처리 결과가 이보다 오래되면 stale |
| `color_hfov_deg` (70.36), `depth_hfov_deg` (89.90), `depth_vfov_deg` (58.63) | 이 노드의 카메라 모델: 주점은 이미지 중앙. D435, 640×360 기준. `camera_info` 나 장치의 공장 보정값은 읽지 않음 |
| 토픽과 프레임 | `color_topic`, `depth_topic`, `output_topic`, `output_frame`, `base_frame`, `color_frame`, `depth_frame` (읽기 전용) |

모든 단계가 노드 파라미터라서 실행 중에 바꿀 수 있다 (파라미터 서비스, `srf param set`, 또는 RealSense 뷰어 패널). 노드는 `"RealSense depth processing"` diagnostics 상태도 낸다. 토픽과 TF 만 읽으므로 실제 카메라, 시뮬레이터 대역, 재생한 bag 어디서나 똑같이 동작한다. 그 뒤에 있는 함수들 (`process_depth`, `fit_floor`, `fill_depth_gaps`) 은 순수 함수라 노드 없이도 쓸 수 있다.

## 시작하기

블록을 순서대로 복사해 실행한다. 각 블록은 macOS 와 깨끗한 Ubuntu 24.04, 26.04 머신에서 적힌 그대로 실행해 확인했다 — 카메라는 없어도 된다.

### 1. 준비물

CMake 3.25 이상, C++20 컴파일러, git, zlib · zstd · libsodium (srf-engine 용), libjpeg. [librealsense2](https://github.com/IntelRealSense/librealsense) 는 선택이다: 실제 카메라 device (`realsense_srf::hardware`) 만 이것이 필요하고, 없어도 노드, depth 처리, 테스트를 포함한 나머지는 모두 빌드된다.

**macOS** — Xcode Command Line Tools (컴파일러, git, zlib) 와 [Homebrew](https://brew.sh):

```bash
xcode-select --install
brew install cmake zstd libsodium jpeg-turbo
```

선택, 실제 D435 용: `brew install librealsense`.

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev libzstd-dev libsodium-dev libjpeg-dev
```

선택, 실제 D435 용: Intel apt 저장소의 `librealsense2-dev` — [librealsense Linux 설치 가이드](https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md) 참고. 아래 단계는 이것 없이 실행했다.

macOS 에서는 Apple Clang 21 (Xcode 27) + CMake 3.28, Ubuntu 24.04 에서는 GCC 13 + CMake 3.28, Ubuntu 26.04 에서는 GCC 15 + CMake 4.2 로 테스트했다.

### 2. 소스 받기

```bash
git clone https://github.com/dooboostore-robotics/realsense-srf.git && cd realsense-srf
```

### 3. 구성 (configure)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

이 드라이버는 [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 이 필요하다. 이 저장소 옆에 체크아웃이 있으면 (`../srf-engine`, 또는 `-DSRF_ENGINE_DIR=/path`) 그걸 쓰고, 없으면 첫 configure 때 GitHub 에서 받아오므로 (`-DSRF_ENGINE_GIT_TAG=main`) 네트워크 연결이 필요하다. [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 도 같다 (`../srf-tf`, 또는 `-DSRF_TF_DIR=/path`). configure 는 `realsense_srf: device enabled (librealsense2)` 또는 `librealsense2 not found — device disabled (interface and node still build)` 를 출력한다. 빌드를 빠르게 하려면 `-G Ninja` 를 붙인다 (`brew install ninja` / `sudo apt install ninja-build`).

### 4. 빌드

```bash
cmake --build build -j 4
```

### 5. 테스트

```bash
ctest --test-dir build --output-on-failure
```

`100% tests passed, 0 tests failed out of 1` 이 나와야 한다 (`realsense_srf_tests`: depth→color 정렬, 스테레오 그림자, decimation, 바닥 맞추기, 빈틈 메우기, point cloud, 두 노드, 가짜 카메라로 돌리는 `RealSenseHardware`).

### 6. 실행해 보기

```bash
SRF_TEST_FILTER=depth_processor ./build/realsense_srf_tests
```

`DepthProcessorNode` 를 합성 depth·color 프레임과 TF 트리로 로봇에서와 같은 방식으로 돌리고, 처리된 depth 이미지와 자세 보고를 확인한다. `[ OK ] depth_processor_node_publishes_processed_depth` 와 `all tests passed (2 ran)` 이 나와야 한다. librealsense2 를 설치하고 D435 를 꽂았다면, [srf 프로젝트에서 사용하기](#srf-프로젝트에서-사용하기)에 나온 대로 `RealSenseHardware` 로 `RealSenseNode` 를 만든다.

### 7. 내 프로젝트에서 사용하기

CMake FetchContent 를 쓰면 손으로 clone 할 것이 없다 (프로젝트에 이미 `srf_engine::srf_engine` 과 `srf_tf::srf_tf` 가 없으면 srf-engine 과 srf-tf 도 함께 받아온다):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(realsense_srf GIT_REPOSITORY https://github.com/dooboostore-robotics/realsense-srf.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(realsense_srf)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE realsense_srf::realsense_srf)
if(TARGET realsense_srf::hardware)              # librealsense2 를 찾았을 때
  target_link_libraries(my_robot PRIVATE realsense_srf::hardware)
  target_compile_definitions(my_robot PRIVATE MY_ROBOT_HAS_REALSENSE=1)
endif()
```

또는 `libs/` 아래 git submodule 로 넣을 수도 있다 ([srf-examples](https://github.com/dooboostore-robotics/srf-examples) 가 쓰는 방식). srf-engine 과 srf-tf 를 먼저 넣는다:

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

`GIT_TAG main` 은 최신 커밋을 따라간다. 재현 가능한 빌드가 필요하면 커밋 해시로 고정한다. 노드를 만드는 코드는 다음 섹션에 있다.

### 8. 문제 해결

- **`CMake 3.25 or higher is required`** — CMake 가 너무 오래됐다 (Ubuntu 22.04 기본은 3.22). [Kitware APT 저장소](https://apt.kitware.com/)나 `pip install cmake` 로 새 버전을 설치한다.
- **첫 configure 가 `srf_engine` 에서 멈추거나 실패함** — GitHub 에서 srf-engine 을 clone 하는 중이다. 네트워크/프록시를 확인하거나, 이 저장소 옆에 직접 clone 한 뒤 (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) 다시 configure 한다.
- **`Could NOT find JPEG`** — `jpeg-turbo` (macOS) / `libjpeg-dev` (Ubuntu) 를 설치한다. Homebrew 가 아닌 CMake 를 쓴다면 `-DCMAKE_PREFIX_PATH="$(brew --prefix jpeg-turbo)"` 도 넘긴다.
- **`librealsense2 not found — device disabled`** — SDK 가 없으면 정상이다. CMake 와 pkg-config 가 찾지 않는 곳에 설치돼 있다면 `-DREALSENSE_SRF_LIBREALSENSE_ROOT=/path/to/prefix` 를 넘긴다.
- **카메라가 시작되지 않음 (까닭은 로그와 `diagnostics` 에)** — 대개 요청한 스트림 크기/주기를 카메라나 USB 2 연결이 지원하지 않는 것이다. `RealSenseHardware::Options` 를 바꾼다 (아래 참고). 드라이버는 1초마다 다시 시도한다.
- **컴파일러나 CMake 버전을 바꾼 뒤 이상한 오류가 남** — 새 빌드 디렉터리로 configure 하거나 `build/` 를 지운다.
- **빌드 중 머신이 극도로 느려지거나 컴파일러가 강제 종료됨** — 기본 Makefile 생성기에서 숫자 없이 `-j` 를 쓰면 모든 컴파일 작업을 한꺼번에 시작한다. 그래서 여기 빌드 명령은 `-j 4` 로 적혀 있다. 코어와 RAM 이 더 많으면 숫자를 올리거나 (작업당 약 1 GB), 알아서 적당한 수를 고르는 `-G Ninja` 로 configure 한다.

## srf 프로젝트에서 사용하기

[시작하기 › 7](#7-내-프로젝트에서-사용하기) 처럼 라이브러리를 빌드에 추가한 뒤 노드를 만든다:

```cpp
#include "realsense_srf/hardware/realsense_hardware.hpp"
#include "realsense_srf/nodes/realsense_node.hpp"
#include "srf_engine/device/device_manager.hpp"  // context.devices()

realsense_srf::RealSenseHardware::Options options;   // device 기본값은 아래 참고
realsense_srf::RealSenseNode camera(context, std::make_unique<realsense_srf::RealSenseHardware>(options));
// ...다른 node 들을 만든 뒤, 하드웨어 루프를 한 번 시작:
context.devices().start();
```

이게 전부다: 노드가 위의 토픽들을 낸다. 이름과 주기는 srf 파라미터로 바꾼다 (생성자의 두 번째, 세 번째 인자가 노드 이름과 파라미터 맵이다):

| 파라미터 | 기본값 |
|---|---|
| `camera_name` | `camera` — 아래 토픽과 프레임 기본값의 앞부분. 로봇에 카메라가 둘이면 서로 다르게 준다 (읽기 전용) |
| `color_topic` / `depth_topic` | `camera/color/image_raw` / `camera/depth/image_rect_raw` (읽기 전용) |
| `color_frame` / `depth_frame` | `camera_color_optical_frame` / `camera_depth_optical_frame` (읽기 전용) |
| `diagnostics_topic` | `diagnostics` (읽기 전용) |
| `period` | `1/30` s — 새 프레임을 가져오는 간격 |
| `depth_period` | `0.2` s — depth 내는 간격 |
| `enable_color` / `enable_depth` | `true` — 끈 stream 은 가져오지도 발행하지도 않음 (실행 중 변경) |
| `enable_color_info` / `enable_depth_info` | `true` — 영상 옆의 `camera_info` (실행 중 변경) |
| `pointcloud` | `false` — 색 입힌 point cloud 발행 (실행 중 변경) |
| `pointcloud_topic` | `camera/depth/color/points` |
| `mask_shadow` | `0.0` — 로봇 가림 영역 왼쪽으로 더 가릴 폭 (컬러 영상 폭 비율). 가까운 그리퍼의 D435 스테레오 그림자가 가끔 너무 가까운 깊이로 잘못 재진다 (실행 중 변경) |
| `pointcloud.allow_no_texture_points` | `false` — ROS realsense2_camera 와 같다: `true` 면 color 영상 밖의 depth 점 (depth 는 90°, color 는 70° 를 본다) 도 rgb 0 으로 남긴다. 받는 쪽은 그 rgb 를 검정으로 읽으면 안 된다 (실행 중 변경) |
| `pointcloud_period` | `0.0` s — 구름 사이 최소 간격 (0 = 뎁스 장마다). 한 장의 해상도는 그대로 (실행 중 변경) |
| `color_hfov_deg` / `depth_hfov_deg` / `depth_vfov_deg` | `70.36` / `89.90` / `58.63` — point cloud 의 카메라 모델 (1 < 값 < 179) |

### Point cloud

`pointcloud` 를 켜면 `RealSenseNode` 가 자기 color · depth 토픽을 읽어 `sensor_msgs/PointCloud2` (`x y z rgb`, FLOAT32, `point_step` 16, frame = depth optical, stamp = depth 촬영 시각) 를 낸다. 동작과 한계:

- 점 수는 발행된 depth image 해상도를 따른다. 기본 `depth_decimation = 4` 면 160×120 (최대 19200 점) 이다. 더 촘촘하게 하려면 `RealSenseHardware::Options::depth_decimation` 을 낮춘다.
- depth 와 color 는 stamp 가 0.02 s 이내인 쌍만 쓴다. 그 시각의 `color_frame` ← `depth_frame` TF 가 있어야 한다.
- color image 밖에 떨어지는 점, color 렌즈에서 더 가까운 것에 가려진 점 (1 cm + 거리의 2 % 여유), `set_mask_provider` 가 준 polygon (color image, 0–1000 좌표) 에 걸리는 점은 버린다.
- 입력 stamp 가 5 s 넘게 뒤로 가면 (시뮬레이터 리셋, bag 반복) 처음부터 다시 처리한다.

### `RealSenseHardware::Options`

| 필드 | 기본값 | 의미 |
|---|---|---|
| `width`, `height` | `640`, `480` | depth 스트림 크기. |
| `color_width`, `color_height` | `320`, `240` | color 스트림 크기 (내는 크기 그대로 촬영. 추가 리사이즈 없음). |
| `fps` | `15` | 두 스트림 공통 주기. |
| `color_encoding` | `jpeg` | `jpeg`, 또는 `rgb8`: 카메라가 준 색 그대로, 손실 없는 기록용 (848×480 · 30 fps = 37 MB/s). |
| `jpeg_quality` | `70` | color JPEG 품질. |
| `color_decimation` | `1` | 추가 color decimation 배수. |
| `depth_decimation` | `4` | depth decimation 배수 (640×480 → 160×120). |
| `enable_color`, `enable_depth` | `true` | 스트림 끄기. |
| `auto_exposure_priority` | `true` | `true`: 어두우면 노출을 늘리느라 color 가 (point cloud 도 함께) `fps` 아래로 떨어진다. `false`: `fps` 를 지키고 영상이 어두워진다. |
| `serial` | `""` | 시리얼 번호로 장치 선택. 비우면 이 프로세스의 다른 `RealSenseHardware` 가 안 쓰는 첫 번째 장치. |

### 뽑았다 다시 꽂기

`RealSenseHardware` 는 카메라를 스스로 다시 연다. 앱은 할 일이 없다. 켤 때 카메라가 없거나, 켜지지 않거나, 뽑히거나, 2초 (첫 프레임은 5초) 동안 아무것도 안 오면 `stop()` 할 때까지 1초마다 찾는다:

- `serial` 이 있으면 그 카메라만 쓴다. 없으면 쓰던 카메라를 기다리고, 10초가 지나면 이 프로세스의 다른 `RealSenseHardware` 가 안 쓰는 아무 카메라나 쓴다.
- 옛 영상은 내지 않고, 프레임 수는 이어서 세며, 시각은 뒤로 가지 않는다 (컴퓨터 시계를 5초 넘게 뒤로 맞춘 때만 빼고). 보정값은 다시 읽고, `RealSenseNode` 는 다음 영상부터 새 값을 쓴다.
- `stop()` 과 `disconnect()` 는 찾는 것도 멈추며, librealsense 가 카메라를 여는 중이어도 2초 안에 돌아온다. 그 스레드는 혼자 끝나고, 다음 `start()` 는 그것이 끝나면 카메라를 얻는다.
- `start()` 는 첫 시도가 끝나면 돌아오므로, 카메라가 있으면 바로 `calibration()` 을 읽을 수 있다.

지금 어떤지는 `diagnostics` (모든 뷰어의 상태 줄) 에 나오고, 값에 `state`, `waiting` (프레임이 없는 지 몇 초), `reconnects`, `usb` 가 있다:

| `state` | 수준 | 메시지 |
|---|---|---|
| `starting` (켜는 중) | 경고 | `starting`, 또는 `starting - looking for it (12 s): no camera on USB - plug it in` |
| `streaming` (나옴) | 정상 | `streaming`, 다시 붙은 뒤에는 `streaming (reconnected: 2)` |
| `lost` (빠짐) | 오류 | `disconnected - looking for it (12 s): …` 와 까닭 |
| `stopped` (일부러 쉼) | 정상 | `stopped on purpose` |

`RealSenseNode` 에는 상태가 있다 ([lifecycle](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/lifecycle_KO.md)): 첫 프레임이 오면 `active`, 카메라가 없거나 아무것도 안 보내는 동안 `inactive`, 다시 프레임이 오면 다시 `active` 다. `realsense/change_state` 에 `deactivate` 를 주면 카메라를 연 채 토픽을 모두 멈추고, `cleanup` 은 카메라를 닫는다. 사람이 끈 노드는 사람이 켤 때까지 꺼져 있다. 앱이 할 일은 없다.

USB 2 포트나 케이블이면 메시지 끝에 `USB 2: depth may not arrive, use a USB 3 port and cable` 이 붙는다. 가짜 카메라로 시험했고, 진짜 카메라가 얼마나 빨리 돌아오는지는 아직 재지 않았다.

### CMake 옵션

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `REALSENSE_SRF_BUILD_HARDWARE` | `ON` | librealsense2 를 찾으면 `realsense_srf::hardware` 를 빌드. |
| `REALSENSE_SRF_LIBREALSENSE_ROOT` | — | CMake 와 pkg-config 가 못 찾을 때 쓰는 librealsense2 설치 prefix. |
| `REALSENSE_SRF_BUILD_TESTS` | 최상위 프로젝트일 때 `ON` | 단위 테스트 빌드. |

`realsense_srf::hardware` 를 링크하는 실행 파일에는 librealsense2 로 가는 rpath 가 들어가므로 `LD_LIBRARY_PATH` 가 필요 없다.

## 현재 한계

- 스트림 프로파일은 설정한 그대로 요청한다. 카메라가 그 크기/주기를 지원하지 않으면 시작이 실패하고 (로그에 남고 1초마다 다시 시도) 로봇은 카메라 없이 돌아간다. `realsense-ros` 처럼 가장 가까운 지원 프로파일로 대체하는 기능은 계획 중이다.
- `DepthProcessorNode` 는 화각(field-of-view) 기반 카메라 모델을 쓴다. `RealSenseNode` 가 `camera_info` 로 내고 point cloud 에 쓰는 공장 보정값은 쓰지 않는다.
- `diagnostics` 의 상태 이름은 다른 모델이나 두 번째 카메라여도 늘 `RealSense D435` 이다. `hardware_id` (시리얼 번호) 로 구분해야 한다.

## 뷰어 플러그인

![웹 뷰어의 RealSense Camera 탭, 시뮬레이션 D435: 컬러 · 깊이 · 색 입힌 점구름, 오른쪽에 상태 패널](docs/images/realsense-view.jpg)

*시뮬레이션 카메라를 붙인 웹 플러그인 (multi-control-ws 시뮬레이터). 검은 모양은 그리퍼다: 깊이 카메라에는 너무 가깝다. 이때는 8–10 fps 로 돌았다 (시뮬레이터와 뷰어를 바쁜 노트북 한 대에서 함께 돌렸다).*

[srf-viz](https://github.com/dooboostore-robotics/srf-viz) 뷰어(Qt, 터미널, 웹)용 선택 패널로, `RealSenseSensor` 가 내는 카메라의 `diagnostics` 상태를 보여 준다: 레벨과 메시지, **color / depth fps 와 프레임 경과 시간**, 프레임 수, 시리얼 번호, 펌웨어, 토픽. 3초 동안 아무것도 오지 않으면 "no data" 로 표시한다. 패널은 토픽과 노드의 파라미터 서비스만 쓰고 장치에는 손대지 않으므로, 다른 머신의 뷰어에서도 동작한다.

웹과 Qt 뷰어에는 **RealSense 카메라** 탭이 있다: 고른 App 마다 색, 깊이, 점 구름을 나란히 보이고 저마다 끄고 켠다. 영상은 탭이 열려 있을 때만 받는다.

Qt 패널에는 color, depth, point cloud 를 켜고 끄는 버튼도 있다. `DepthProcessorNode` 가 돌고 있으면, Qt 와 웹 패널은 각 단계를 켜고 끄는 토글 (노드의 파라미터를 통해) 과 이번 프레임의 바닥 보정량, 메운 픽셀 수 (`<output_topic>/pose`, 플러그인이 전달함) 도 보여 준다.

웹 플러그인은 **RealSense Camera** 탭도 더한다: color, depth (`DepthProcessorNode` 가 있으면 처리된 것), 색 입힌 point cloud (회전 · 이동 · 확대) 와 fps. 브라우저가 꺼 둔 토픽은 "off — click to turn on" 으로 표시되고, 누르면 다시 구독한다.

| 뷰어 | 라이브러리 (`viz/`) | 뷰어 main 에서 등록 | Plugin id |
|---|---|---|---|
| Qt | `realsense_srf::viz_qt` (`viz/qt/realsense_srf_qt_plugin.hpp`) | `realsense_srf::viz::register_qt_plugin(registry);` | `realsense` (dock "RealSense", 탭 "RealSense 카메라") |
| 터미널 | `realsense_srf::viz_tui` (`viz/tui/realsense_plugin.hpp`) | `registry.add("realsense", [] { return std::make_unique<realsense_srf::viz::RealSenseTuiPlugin>(); });` | `realsense` (메인 메뉴 → "RealSense Camera" 화면) |
| 웹 | `realsense_srf::viz_web` (`viz/web/realsense_srf_web_plugin.hpp`) | `realsense_srf::viz::register_web_plugin(registry);` | `realsense` (tab "RealSense Camera", panel "RealSense") |

각 `register_*_plugin` 은 상태 이름을 선택 인자로 받는다 — `diagnostics` 에 나오는 이름이며 기본값은 `"RealSense D435"` 이다. Qt 용은 두 노드의 이름과 처리된 토픽도 받고, 웹용은 `RealSenseWebOptions{status_name, depth_processor, processed_topic, color_topic, depth_topic, points_topic}` 를 받는다. 웹 플러그인은 `srf_viz::web::VizWebPlugin` 이다: `configure()` 가 이 저장소의 `artifacts/viz/web` (`viz/web/front/*.ts` 로 지은 `realsense_srf.js` 가 들어 있음)를 gateway 의 정적 폴더에 추가하므로, 앱에 JS 를 복사할 필요가 없다.

각 라이브러리는 해당 srf-viz target (`srf_viz::qt`, `srf_viz::tui`, `srf_viz::web`)이 있을 때만 빌드된다. 뷰어 앱은 srf-viz 빌드 안에서 빌드되는데 srf-viz 는 이 드라이버를 추가하지 않으므로, 앱 뷰어가 직접 `viz/` 를 추가한다 — 여러 번 추가해도 안전하다:

```cmake
add_subdirectory(<path>/realsense-srf/viz ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_viz)
target_link_libraries(my_viz_web PRIVATE realsense_srf::viz_web)   # 또는 realsense_srf::viz_qt · realsense_srf::viz_tui
```

이 저장소의 `CMakeLists.txt` 도 마지막에 `add_subdirectory(viz)` 가 있어서, srf-viz 가 드라이버보다 먼저 추가돼 있으면 플러그인을 빌드한다. 예: srf-examples 의 `recycling-ws/viz/web`, `default-ws/viz/web`, `default-ws/viz/qt`.

## 시뮬레이터

렌더러로 `realsense_srf::RealSenseBaseHardware` 를 구현하고 (`RealSenseImage` 에 JPEG/RGB color 와 16UC1 depth 를 채우고, `stamp` 를 렌더 시각으로 설정), 그 참조를 같은 `RealSenseNode` 에 넘긴다 (`RealSenseNode node(context, my_sim_camera);` — 빌려 쓰는 것이지 소유하지 않음). `align_depth.hpp` 와 `stereo_shadow` 는 시뮬레이션 depth 를 D435 의 depth 처럼 보이게 만드는 데 도움이 된다.

`simulator/` 에 srf-simulator 용으로 그런 카메라가 있다 (`realsense_srf::simulator::SimulatedRealSenseHardware`, CMake target `realsense_srf::simulator`. Qt 패널은 `realsense_srf::simulator_qt`). D435 의 depth 잡음은 손에 든 실물 D435 (848×480 을 2 로 솎음, 2026-12-22 · 23 녹화) 로 잰 값이고 `DepthModel::d435()` 에 있다. 필드를 0 으로 두면 그 효과가 꺼진다:

| 필드 | 값 | 뜻 |
|---|---|---|
| `depth_sigma`, `noise_range` | 1 m 에서 1.7 mm, 2.8 m | 잔무늬가 있는 면 (바닥, 책상): σ = `depth_sigma` · z² · (1 + (z / `noise_range`)²), 1 m 에서 2 mm, 2 m 10 mm. 다음 줄 값을 넘지 않는다 |
| `plain_sigma` | 1 m 에서 9.5 mm | 잔무늬가 없는 면 (칠한 벽): σ = `plain_sigma` · z², 2 m 에서 38 mm, 4 m 0.15 m. 어느 쪽인지는 렌더한 영상에서 읽는다 |
| `correlation_width`, `correlation_height` | 21 × 15 px | 이웃 화소가 같은 오차를 나눠 가져, 가까운 점끼리 평균 내도 사라지지 않는다 |
| `disparity_step` | 1/32 px | depth 가 계단으로 나온다 (4 m 에서 2.4 cm) |
| `edge_band`, `flying_ratio` | 3 px, 0.02 | depth 경계 옆의 값 없는 띠. 그중 조금만 사이 값을 갖는다 |
| `hole_ratio` | 0.007 | 평평한 면에 난 작은 구멍의 비율 |
| `held_ratio`, `held_distance` | 0.2, 5 px | 잡음의 이만큼은 화면이 그만큼 움직일 때까지 장이 바뀌어도 남는다 |
| `false_ratio`, `false_size` | 0.02, 7 px | `min_z` 보다 가까운 것과 그 가림 그림자에는 depth 가 없고, 잘못 짝지은 작은 덩어리만 이만큼 흩어진다 (평균 넓이 `false_size`²). 덩어리마다 `min_z` 와 먼 곳 사이의 아무 depth 하나다 |
| `false_shadow_ratio` | 0.004 | 나머지 것들의 가림 그림자에서 같은 비율 |
| `false_held_ratio` | 0.4 | 덩어리의 이만큼은 장이 바뀌어도 남는다 (화면이 `held_distance` 만큼 움직일 때까지) |

화소는 폭 848 스트림 기준이고 `depth_width` 에 맞춰 줄어든다. `SimulatedRealSenseOptions::exposure` (실내의 실물 D435 는 0.03 s) 는 카메라가 돌 때 color 영상을 번지게 하고, `auto_exposure_target` 은 밝기가 장면을 따라가게 한다. 둘 다 기본은 꺼짐이다. `calibration()` 은 영상을 그린 렌즈 그대로를 준다. `min_z` (14.2 cm) 는 640×360 스트림의 값이다. 폭 848 스트림은 17 cm 보다 가까운 면을 잃으니, 그것을 흉내 낼 때는 `min_z = 0.169` 로 둔다. 어두운 면과 번들거리는 금속에 구멍이 더 나는 것 (재지 않았다) 과, 칠한 벽이 3 m 에서 더 흔들리는 것 (벽 하나에서 잰 값 0.11 m, 시뮬 0.07 m) 은 흉내 내지 않는다.

## 잰 값

실물: 손에 든 D435 하나를 노트북에 꽂은 2026-12-23 녹화. 시뮬: 같은 노트북, 위 잡음을 넣은 `SimulatedRealSenseHardware`, 4.4 × 3.8 m 미로가 있는 방, 줄마다 8번. **아직 재지 않은 것**: 로봇에서의 CPU · 늦음 · 프레임 주기, 자로 잰 거리와 견준 depth 의 정확도, 뽑았다 꽂은 진짜 카메라가 돌아오는 시간.

가짜 depth. 영상의 12 % 넘게 depth 가 없는 (무언가 너무 가까운) 프레임을 6장마다 하나씩 봤다:

| | 실물 D435 | `DepthModel::d435()` |
|---|---|---|
| 그런 구멍의 화소 가운데 틀린 depth 가 나온 비율 | 1.6–2.6 % (녹화 7개. 여덟째에는 그런 프레임이 없음) | `false_ratio` 2 % |

이 카메라로 한 SLAM, 길과 센서마다 (성공 = 한 번도 30 cm · 5° 넘게 벗어나지 않음):

| 길 | 센서 | 성공, 시뮬 | 지도의 벽 두께: 실물, 한 번 | 지도의 벽 두께: 시뮬, 가운뎃값 |
|---|---|---|---|---|
| 미로 안 | 카메라만 | 8 중 8 | 5.8 cm | 2.1 cm |
| 미로 안 | 카메라 + 폰 자이로 | 8 중 8 | 4.4 cm | 1.7 cm |
| 바깥에서 안으로 | 카메라만 | **8 중 0** | 잴 수 없었음 | 6.3 cm (8번 가운데 4번은 잴 수 없었음) |
| 바깥에서 안으로 | 카메라 + 폰 자이로 | 8 중 8 | 5.6 cm | 1.7 cm |

- 카메라만으로 실패하는 까닭은 잡음이 아니다. depth 잡음을 모두 꺼도 8 중 0 이다.
- 시뮬은 실물보다 쉽다. 벽 두께가 실물의 절반도 안 된다. 실물에는 참 자세가 없어 성공 횟수도 없다.

## 디렉터리 구조

```
include/realsense_srf/  hardware/realsense_base_hardware.hpp  hardware/realsense_hardware.hpp  devices/sensor/realsense_sensor.hpp  frame_encode.hpp  align_depth.hpp
                        depth_processing.hpp  point_cloud.hpp  nodes/realsense_node.hpp  nodes/depth_processor_node.hpp
src/                    hardware/realsense_hardware.cpp  hardware/realsense_link.cpp (librealsense)  devices/sensor/realsense_sensor.cpp  frame_encode.cpp  align_depth.cpp  depth_processing.cpp  point_cloud.cpp
                        nodes/realsense_node.cpp  nodes/depth_processor_node.cpp
docs/                   architecture.md
tests/                  test_realsense_hardware.cpp (가짜 카메라)  test_align_depth.cpp  test_depth_processing.cpp  test_depth_processor_node.cpp  test_point_cloud.cpp  test_realsense_node.cpp
simulator/                    srf-simulator 용 시뮬 RealSense: include/realsense_srf/simulator/ src/ qt/ (패널) tests/ — "시뮬레이터" 참고
viz/                    viewer plugins: core/ (공통) qt/ tui/ web/ tests/ — see "Viewer plugins"
```

## 라이선스

MIT — [LICENSE](LICENSE) 참고.

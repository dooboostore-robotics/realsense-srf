cmake_minimum_required(VERSION 3.25)
project(realsense_srf VERSION 0.0.1 LANGUAGES CXX)

# srf_engine::srf_engine comes from the parent project, a srf-engine checkout (default: next to this repo),
# or — when neither is there — GitHub, fetched once on the first configure (SRF_ENGINE_GIT_TAG).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

# srf_tf::srf_tf (TF buffer, listener, broadcasters): from the parent project, or a srf-tf checkout next to this repo.
if(NOT TARGET srf_tf::srf_tf)
  set(SRF_TF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-tf" CACHE PATH "srf-tf checkout (fetched from GitHub when missing)")
  if(EXISTS "${SRF_TF_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_TF_DIR} srf_tf_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_tf GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-tf.git GIT_TAG main GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_tf)
  endif()
endif()

option(REALSENSE_SRF_BUILD_TESTS "Build realsense_srf tests" ${PROJECT_IS_TOP_LEVEL})

# Camera interface, frame helpers (JPEG, decimation, depth→color alignment) and the image sensor node.
# Needs no librealsense2, so a simulator can implement RealSenseBaseHardware and reuse the node.
find_package(JPEG REQUIRED)
add_library(realsense_srf STATIC
  src/nodes/realsense_node.cpp
  src/devices/sensor/realsense_sensor.cpp
  src/frame_encode.cpp
  src/align_depth.cpp
  src/depth_processing.cpp
  src/point_cloud.cpp
  src/nodes/depth_processor_node.cpp)
add_library(realsense_srf::realsense_srf ALIAS realsense_srf)
target_include_directories(realsense_srf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(realsense_srf PUBLIC srf_engine::srf_engine srf_tf::srf_tf JPEG::JPEG)

# The real device (librealsense2). Built only when librealsense2 is found; check with if(TARGET realsense_srf::hardware).
# Point REALSENSE_SRF_LIBREALSENSE_ROOT, CMAKE_PREFIX_PATH or PKG_CONFIG_PATH at a non-standard install.
option(REALSENSE_SRF_BUILD_HARDWARE "Build the librealsense2 device" ON)
set(REALSENSE_SRF_LIBREALSENSE_ROOT "" CACHE PATH "librealsense2 install prefix (only if CMake/pkg-config cannot find it)")
if(REALSENSE_SRF_BUILD_HARDWARE)
  if(REALSENSE_SRF_LIBREALSENSE_ROOT)
    list(PREPEND CMAKE_PREFIX_PATH "${REALSENSE_SRF_LIBREALSENSE_ROOT}")
    set(ENV{PKG_CONFIG_PATH}
        "${REALSENSE_SRF_LIBREALSENSE_ROOT}/lib/pkgconfig:${REALSENSE_SRF_LIBREALSENSE_ROOT}/lib/aarch64-linux-gnu/pkgconfig:$ENV{PKG_CONFIG_PATH}")
  endif()
  set(_rs2_target "")
  set(_rs2_dirs "")
  find_package(realsense2 QUIET)
  if(TARGET realsense2::realsense2)
    set(_rs2_target realsense2::realsense2)
    get_target_property(_rs2_library realsense2::realsense2 IMPORTED_LOCATION)
    if(NOT _rs2_library)
      get_target_property(_rs2_library realsense2::realsense2 IMPORTED_LOCATION_NONE)
    endif()
    if(_rs2_library)
      get_filename_component(_rs2_dirs "${_rs2_library}" DIRECTORY)
    endif()
  else()
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
      pkg_check_modules(REALSENSE_SRF_RS2 QUIET IMPORTED_TARGET realsense2)
      if(TARGET PkgConfig::REALSENSE_SRF_RS2)
        set(_rs2_target PkgConfig::REALSENSE_SRF_RS2)
        set(_rs2_dirs ${REALSENSE_SRF_RS2_LIBRARY_DIRS})
      endif()
    endif()
  endif()
  if(_rs2_target)
    add_library(realsense_srf_hardware STATIC src/hardware/realsense_hardware.cpp src/hardware/realsense_link.cpp)
    add_library(realsense_srf::hardware ALIAS realsense_srf_hardware)
    target_link_libraries(realsense_srf_hardware PUBLIC realsense_srf ${_rs2_target})
    # Executables that link the device find librealsense2 at run time without LD_LIBRARY_PATH.
    foreach(_dir IN LISTS _rs2_dirs)
      target_link_options(realsense_srf_hardware INTERFACE "LINKER:-rpath,${_dir}")
    endforeach()
    message(STATUS "realsense_srf: device enabled (librealsense2)")
  else()
    message(STATUS "realsense_srf: librealsense2 not found — device disabled (interface and node still build)")
  endif()
endif()

if(REALSENSE_SRF_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(realsense_srf_tests tests/test_align_depth.cpp tests/test_depth_processing.cpp tests/test_depth_processor_node.cpp tests/test_point_cloud.cpp tests/test_realsense_node.cpp tests/test_realsense_lifecycle.cpp
    src/hardware/realsense_hardware.cpp  # the device without librealsense: tests/test_realsense_hardware.cpp (included by test_realsense_lifecycle.cpp) stands in for realsense_link.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(realsense_srf_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests src)
  target_link_libraries(realsense_srf_tests PRIVATE realsense_srf::realsense_srf)
  target_compile_options(realsense_srf_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME realsense_srf_tests COMMAND realsense_srf_tests)
endif()

# Viewer plugins (optional): built only when the srf-viz targets exist (srf-viz added before this driver).
# App viewers built elsewhere add viz/ themselves — see README "Viewer plugins".
add_subdirectory(viz)

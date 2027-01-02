# Simulator plugins (optional): a simulated RealSense (D435 / D405) that plugs into srf-simulator and exposes the same
# RealSenseBaseHardware interface as the real device, plus its Qt panel. Each library is built only where its srf-simulator
# target exists, so add this folder after srf-simulator — from this driver's CMakeLists or straight from the app:
#   add_subdirectory(<realsense-srf>/simulator ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_simulator)
# Adding it twice is safe (the targets are defined once).
if(TARGET srf_simulator::render AND TARGET realsense_srf::realsense_srf AND NOT TARGET realsense_srf_simulator)
  add_library(realsense_srf_simulator STATIC src/hardware/simulated_realsense_hardware.cpp src/depth_model.cpp)
  add_library(realsense_srf::simulator ALIAS realsense_srf_simulator)
  target_include_directories(realsense_srf_simulator PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(realsense_srf_simulator PUBLIC realsense_srf::realsense_srf srf_simulator::srf_simulator srf_simulator::render)
  target_compile_features(realsense_srf_simulator PUBLIC cxx_std_20)
endif()

if(REALSENSE_SRF_BUILD_TESTS AND TARGET realsense_srf_simulator AND NOT TARGET realsense_srf_simulator_tests)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)
  add_executable(realsense_srf_simulator_tests tests/test_depth_model.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(realsense_srf_simulator_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(realsense_srf_simulator_tests PRIVATE realsense_srf::simulator)
  target_compile_options(realsense_srf_simulator_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME realsense_srf_simulator_tests COMMAND realsense_srf_simulator_tests)
endif()

if(TARGET realsense_srf_simulator AND TARGET srf_simulator::scene AND NOT TARGET realsense_srf_simulator_qt)
  add_library(realsense_srf_simulator_qt STATIC qt/realsense_simulator_panel.cpp qt/realsense_simulator_panel.hpp)
  add_library(realsense_srf::simulator_qt ALIAS realsense_srf_simulator_qt)
  target_include_directories(realsense_srf_simulator_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(realsense_srf_simulator_qt PUBLIC realsense_srf_simulator srf_simulator::scene)
endif()

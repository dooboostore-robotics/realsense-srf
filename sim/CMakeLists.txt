# Simulator plugins (optional): a simulated RealSense (D435 / D405) that plugs into srf-simulator and exposes the same
# RealSenseCamera interface as the real device, plus its Qt panel. Each library is built only where its srf-simulator
# target exists, so add this folder after srf-simulator — from this driver's CMakeLists or straight from the app:
#   add_subdirectory(<realsense-srf>/sim ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_sim)
# Adding it twice is safe (the targets are defined once).
if(TARGET srf_simulator::render AND TARGET realsense_srf::realsense_srf AND NOT TARGET realsense_srf_sim)
  add_library(realsense_srf_sim STATIC src/simulated_realsense.cpp src/depth_model.cpp)
  add_library(realsense_srf::sim ALIAS realsense_srf_sim)
  target_include_directories(realsense_srf_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(realsense_srf_sim PUBLIC realsense_srf::realsense_srf srf_simulator::srf_simulator srf_simulator::render)
  target_compile_features(realsense_srf_sim PUBLIC cxx_std_20)
endif()

if(TARGET realsense_srf_sim AND TARGET srf_simulator::scene AND NOT TARGET realsense_srf_sim_qt)
  add_library(realsense_srf_sim_qt STATIC qt/realsense_sim_panel.cpp qt/realsense_sim_panel.hpp)
  add_library(realsense_srf::sim_qt ALIAS realsense_srf_sim_qt)
  target_include_directories(realsense_srf_sim_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(realsense_srf_sim_qt PUBLIC realsense_srf_sim srf_simulator::scene)
endif()

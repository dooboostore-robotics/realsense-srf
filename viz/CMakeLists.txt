# Viewer plugins (Qt · terminal · web). Each library is built only where its srf-viz target exists, so this folder
# can be added from the driver's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<realsense-srf>/viz ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
if(TARGET srf_viz::qt AND NOT TARGET realsense_srf_viz_qt)
  add_library(realsense_srf_viz_qt STATIC qt/realsense_srf_qt_plugin.cpp)
  add_library(realsense_srf::viz_qt ALIAS realsense_srf_viz_qt)
  set_target_properties(realsense_srf_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(realsense_srf_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(realsense_srf_viz_qt PUBLIC srf_viz::qt)
endif()

if(TARGET srf_viz::tui AND NOT TARGET realsense_srf_viz_tui)
  add_library(realsense_srf_viz_tui STATIC tui/realsense_srf_tui_plugin.cpp)
  add_library(realsense_srf::viz_tui ALIAS realsense_srf_viz_tui)
  target_include_directories(realsense_srf_viz_tui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/tui)
  target_link_libraries(realsense_srf_viz_tui PUBLIC srf_viz::tui)
endif()

if(TARGET srf_viz::web AND NOT TARGET realsense_srf_viz_web)
  add_library(realsense_srf_viz_web STATIC web/realsense_srf_web_plugin.cpp)
  add_library(realsense_srf::viz_web ALIAS realsense_srf_viz_web)
  target_include_directories(realsense_srf_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(realsense_srf_viz_web PUBLIC srf_viz::web)
  target_compile_definitions(realsense_srf_viz_web PRIVATE REALSENSE_SRF_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/web/www")
endif()

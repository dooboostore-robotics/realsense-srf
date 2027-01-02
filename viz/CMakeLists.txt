# Viewer plugins (core · Qt · web · terminal). Each library is built only where its srf-viz target exists, so this folder
# can be added from the driver's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<realsense-srf>/viz ${CMAKE_CURRENT_BINARY_DIR}/realsense_srf_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
#
# core/  — Qt · 터미널이 같이 쓰는 화면과 상관없는 모델 · 글 규칙 (realsense_srf::viz_core)
# qt/    — Qt 패널 (realsense_srf::viz_qt)   web/ — 웹 패널 (realsense_srf::viz_web)   tui/ — 터미널 화면 (realsense_srf::viz_tui)   tests/ — 시험
add_compile_definitions(REALSENSE_SRF_LANG="${CMAKE_CURRENT_SOURCE_DIR}/../configs/lang")  # the texts: a plugin gives this folder to host.add_lang

if(TARGET srf_viz::core AND NOT TARGET realsense_srf_viz_core)
  add_library(realsense_srf_viz_core STATIC core/camera_inbox.cpp core/realsense_report.cpp)
  add_library(realsense_srf::viz_core ALIAS realsense_srf_viz_core)
  target_include_directories(realsense_srf_viz_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(realsense_srf_viz_core PUBLIC srf_viz::core)
  target_compile_options(realsense_srf_viz_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::qt AND TARGET realsense_srf_viz_core AND NOT TARGET realsense_srf_viz_qt)
  add_library(realsense_srf_viz_qt STATIC qt/camera_pane.cpp qt/camera_set.cpp qt/camera_tab.cpp
    qt/live_points.cpp qt/orbit_cloud_view.cpp qt/picture_view.cpp qt/realsense_srf_qt_plugin.cpp)
  add_library(realsense_srf::viz_qt ALIAS realsense_srf_viz_qt)
  set_target_properties(realsense_srf_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(realsense_srf_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(realsense_srf_viz_qt PUBLIC srf_viz::qt realsense_srf::viz_core)
endif()

if(TARGET srf_viz::web AND NOT TARGET realsense_srf_viz_web)
  add_library(realsense_srf_viz_web STATIC web/realsense_srf_web_plugin.cpp)
  add_library(realsense_srf::viz_web ALIAS realsense_srf_viz_web)
  target_include_directories(realsense_srf_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(realsense_srf_viz_web PUBLIC srf_viz::web)
  target_compile_definitions(realsense_srf_viz_web PRIVATE REALSENSE_SRF_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/../artifacts/viz/web")
  srf_viz_web_library(realsense_srf_viz_web)  # web/front/*.ts → ../artifacts/viz/web/realsense_srf.js
endif()

if(TARGET srf_viz::tui AND TARGET realsense_srf_viz_core AND NOT TARGET realsense_srf_viz_tui)
  add_library(realsense_srf_viz_tui STATIC tui/realsense_page.cpp tui/realsense_plugin.cpp)
  add_library(realsense_srf::viz_tui ALIAS realsense_srf_viz_tui)
  target_link_libraries(realsense_srf_viz_tui PUBLIC realsense_srf::viz_core srf_viz::tui)
  target_compile_options(realsense_srf_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
  if(REALSENSE_SRF_VIZ_BUILD_TESTS)
    get_target_property(_realsense_srf_viz_engine_dir srf_engine SOURCE_DIR)  # 엔진 시험 틀 (srf-engine/tests)
    add_executable(realsense_srf_viz_tests tests/test_realsense.cpp ${_realsense_srf_viz_engine_dir}/tests/test_main.cpp)
    target_include_directories(realsense_srf_viz_tests PRIVATE ${_realsense_srf_viz_engine_dir}/tests)
    target_link_libraries(realsense_srf_viz_tests PRIVATE realsense_srf::viz_tui)
    target_compile_options(realsense_srf_viz_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME realsense_srf_viz_tests COMMAND realsense_srf_viz_tests)
  endif()
endif()

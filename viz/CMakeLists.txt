# Viewer plugins (core · Qt · web · terminal). Each is built only where its srf-viz target exists, so this folder can be added from srf-localization's own CMakeLists
# (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<srf-localization>/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_localization_viz)
# Adding it twice is safe (the target is defined once). The display only reads topics, so it does not link srf_localization itself.
#
# core/  — Qt · 터미널이 같이 쓰는 화면과 상관없는 모델 · 글 규칙 (srf_localization::viz_core)
# qt/    — Qt 패널 (srf_localization::viz_qt)   web/ — 웹 패널 (srf_localization::viz_web)   tui/ — 터미널 화면 (srf_localization::viz_tui)   tests/ — 시험
if(TARGET srf_viz::core AND NOT TARGET srf_localization_viz_core)
  add_library(srf_localization_viz_core STATIC core/odometry_layer.cpp core/odometry_model.cpp core/odometry_reading.cpp)
  add_library(srf_localization::viz_core ALIAS srf_localization_viz_core)
  target_include_directories(srf_localization_viz_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
  target_link_libraries(srf_localization_viz_core PUBLIC srf_viz::core)
  target_compile_options(srf_localization_viz_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::qt AND TARGET srf_localization_viz_core AND NOT TARGET srf_localization_viz_qt)
  add_library(srf_localization_viz_qt STATIC qt/odometry_plugin.cpp)
  add_library(srf_localization::viz_qt ALIAS srf_localization_viz_qt)
  set_target_properties(srf_localization_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(srf_localization_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(srf_localization_viz_qt PUBLIC srf_viz::qt srf_localization::viz_core)
  target_compile_options(srf_localization_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::web AND NOT TARGET srf_localization_viz_web)
  add_library(srf_localization_viz_web STATIC web/srf_localization_web_plugins.cpp)
  add_library(srf_localization::viz_web ALIAS srf_localization_viz_web)
  target_include_directories(srf_localization_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(srf_localization_viz_web PUBLIC srf_viz::web)
  target_compile_definitions(srf_localization_viz_web PRIVATE SRF_LOCALIZATION_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/../artifacts/viz/web")
  target_compile_options(srf_localization_viz_web PRIVATE -Wall -Wextra -Wpedantic)
  srf_viz_web_library(srf_localization_viz_web)  # web/front/*.ts → ../artifacts/viz/web/srf_localization.js
endif()

if(TARGET srf_viz::tui AND TARGET srf_localization_viz_core AND NOT TARGET srf_localization_viz_tui)
  add_library(srf_localization_viz_tui STATIC tui/odometry_page.cpp tui/odometry_plugin.cpp)
  add_library(srf_localization::viz_tui ALIAS srf_localization_viz_tui)
  target_link_libraries(srf_localization_viz_tui PUBLIC srf_localization::viz_core srf_viz::tui)
  target_compile_options(srf_localization_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
  if(SRF_LOCALIZATION_VIZ_BUILD_TESTS)
    get_target_property(_srf_localization_viz_engine_dir srf_engine SOURCE_DIR)  # 엔진 시험 틀 (srf-engine/tests)
    add_executable(srf_localization_viz_tests tests/test_odometry.cpp ${_srf_localization_viz_engine_dir}/tests/test_main.cpp)
    target_include_directories(srf_localization_viz_tests PRIVATE ${_srf_localization_viz_engine_dir}/tests)
    target_link_libraries(srf_localization_viz_tests PRIVATE srf_localization::viz_tui)
    target_compile_options(srf_localization_viz_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME srf_localization_viz_tests COMMAND srf_localization_viz_tests)
  endif()
endif()

srf_engine_translations(srf_localization_viz_core srf_localization_viz_qt srf_localization_viz_web)  # ../artifacts/lang

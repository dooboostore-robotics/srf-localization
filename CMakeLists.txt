cmake_minimum_required(VERSION 3.25)
project(srf_localization VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_localization_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_localization_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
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
  else()  # not next to this repo: fetch it once on the first configure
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

option(SRF_LOCALIZATION_BUILD_TESTS "Build srf_localization tests" ${_srf_localization_tests_default})

# Localization: wheel odometry (diff_drive_odometry), point-cloud ICP odometry (icp_odometry), camera odometry (visual_odometry) and the EKF that fuses odometry and IMU (ekf).
add_library(srf_localization STATIC
  src/nodes/diff_drive_odometry_node.cpp
  src/nodes/ekf_node.cpp
  src/nodes/icp_odometry_node.cpp
  src/nodes/visual_odometry_node.cpp
  src/nodes/visual_odometry.cpp
  src/nodes/visual_tracker.cpp
  src/nodes/visual_init.cpp
  src/nodes/visual_window.cpp
  src/nodes/icp_odometry_opencl.cpp  # GPU 짝 찾기 — srf_engine 이 OpenCL 을 찾았을 때만 (SRF_ENGINE_HAS_OPENCL)
)
add_library(srf_localization::srf_localization ALIAS srf_localization)
target_include_directories(srf_localization PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
find_package(JPEG REQUIRED)  # visual_odometry: 드라이버가 내는 영상은 JPEG 다
target_link_libraries(srf_localization PUBLIC srf_engine::srf_engine srf_tf::srf_tf PRIVATE JPEG::JPEG)
target_compile_options(srf_localization PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_LOCALIZATION_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_localization_tests
    tests/test_diff_drive_odometry.cpp
    tests/test_ekf.cpp
    tests/test_ekf_3d.cpp
    tests/test_icp_odometry.cpp
    tests/test_odometry_summary.cpp
    tests/test_visual_odometry.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_localization_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests ${CMAKE_CURRENT_SOURCE_DIR}/viz/core)
  target_link_libraries(srf_localization_tests PRIVATE srf_localization::srf_localization)
  srf_engine_translations(srf_localization_tests)  # the tests read the texts of viz/core
  target_compile_options(srf_localization_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_localization_tests COMMAND srf_localization_tests)
endif()

# Viewer plugins (optional): built only when the srf_viz targets (qt · web · tui) exist (srf-viz added before this library).
# App viewers built elsewhere add viz/ themselves, like srf-nav's viz/.
add_subdirectory(viz)

install(TARGETS srf_localization ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

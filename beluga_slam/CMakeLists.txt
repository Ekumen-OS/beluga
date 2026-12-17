# Copyright 2026 Ekumen, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http:#www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.16)

project(beluga_slam VERSION 3.0.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
include(CTest)
include(GNUInstallDirs)
find_package(beluga_estimation REQUIRED)

add_library(beluga_slam src/slam_frontend.cpp src/slam_pipeline.cpp)
add_library(beluga_slam::beluga_slam ALIAS beluga_slam)
set_target_properties(beluga_slam PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(beluga_slam PUBLIC cxx_std_17)
target_link_libraries(beluga_slam PUBLIC beluga_estimation::beluga_estimation)
target_include_directories(
  beluga_slam PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
                     "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")

option(PARANOID "Use warnings as errors" OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(beluga_slam PRIVATE -Wall -Wconversion -Wextra
                         -Wpedantic $<$<BOOL:${PARANOID}>:-Werror>)
endif()

option(BELUGA_SLAM_TEST_CERES "Test against the integrated Ceres pose graph solver" OFF)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_executable(slam_frontend_test test/slam_frontend_test.cpp)
  target_link_libraries(slam_frontend_test PRIVATE beluga_slam GTest::gmock_main)
  if(BELUGA_SLAM_TEST_CERES)
    target_compile_definitions(slam_frontend_test PRIVATE BELUGA_SLAM_TEST_CERES)
  endif()
  gtest_discover_tests(slam_frontend_test)
endif()

set(config_directory "${CMAKE_INSTALL_DATADIR}/beluga_slam/cmake")
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(TARGETS beluga_slam EXPORT beluga_slamTargets)
install(EXPORT beluga_slamTargets NAMESPACE beluga_slam::
        DESTINATION "${config_directory}")
configure_package_config_file(
  cmake/Config.cmake.in "${CMAKE_CURRENT_BINARY_DIR}/beluga_slamConfig.cmake"
  INSTALL_DESTINATION "${config_directory}")
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/beluga_slamConfigVersion.cmake"
  COMPATIBILITY SameMajorVersion)
install(
  FILES "${CMAKE_CURRENT_BINARY_DIR}/beluga_slamConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/beluga_slamConfigVersion.cmake"
  DESTINATION "${config_directory}")

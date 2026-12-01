# Copyright 2026 Ekumen, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

add_executable(ekf_test ekf_test.cpp)
target_link_libraries(ekf_test PRIVATE ${PROJECT_NAME} GTest::gmock_main mocks)
gtest_discover_tests(ekf_test)

add_executable(se2_pose_graph_ceres_test se2_pose_graph_ceres_test.cpp)
target_link_libraries(
  se2_pose_graph_ceres_test PRIVATE ${PROJECT_NAME} Ceres::ceres
                                    GTest::gmock_main)
target_include_directories(se2_pose_graph_ceres_test
                           PRIVATE ${PROJECT_SOURCE_DIR}/src)
gtest_discover_tests(se2_pose_graph_ceres_test)

add_executable(se2_pose_graph_optimizer_test se2_pose_graph_optimizer_test.cpp)
target_link_libraries(
  se2_pose_graph_optimizer_test PRIVATE ${PROJECT_NAME} GTest::gmock_main mocks)
target_compile_definitions(
  se2_pose_graph_optimizer_test
  PRIVATE POSE_GRAPH_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
gtest_discover_tests(se2_pose_graph_optimizer_test)

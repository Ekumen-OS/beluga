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

cmake_minimum_required(VERSION 3.16)
project(beluga_python LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(beluga_estimation REQUIRED)
find_package(pybind11 REQUIRED)
find_package(
  Python3
  COMPONENTS Interpreter Development
  REQUIRED)

pybind11_add_module(
  ${PROJECT_NAME}
  src/module.cpp
  src/common/common_bindings.cpp
  src/core/core_bindings.cpp
  src/variables/variables_bindings.cpp
  src/manifolds/manifolds_bindings.cpp)

target_include_directories(
  ${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)

target_link_libraries(${PROJECT_NAME}
                      PUBLIC beluga_estimation::beluga_estimation)

set(PYTHON_INSTALL_DIR
    "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages")

install(TARGETS ${PROJECT_NAME} DESTINATION "${PYTHON_INSTALL_DIR}")

install(DIRECTORY include/ DESTINATION include)

include(CTest)
if(BUILD_TESTING)
  add_test(NAME pytest COMMAND ${Python3_EXECUTABLE} -m pytest -v
                               ${CMAKE_CURRENT_SOURCE_DIR}/test)
  set(_test_dir "${CMAKE_CURRENT_SOURCE_DIR}/test")
  set_tests_properties(
    pytest
    PROPERTIES ENVIRONMENT
               "PYTHONPATH=$<TARGET_FILE_DIR:${PROJECT_NAME}>:${_test_dir}")
endif()

#!/bin/bash

# Copyright 2023 Ekumen, Inc.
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

# Run clang-tidy for static analysis in the Beluga repository.

[[ -z "${WITHIN_DEV}" ]] && echo -e "\033[1;33mWARNING: Try running this script inside the development container if you experience any issues.\033[0m"

set -o errexit -o xtrace

CMAKE_EXTRA_ARGS=""
COLCON_EXTRA_ARGS=""
# default packages for humble
ROS_PACKAGES="beluga beluga_ros beluga_amcl beluga_system_tests"
# packages included if not humble (with the exception of jazzy/lyrical below)
if [ "${ROS_DISTRO}" != "humble" ]; then
    ROS_PACKAGES="beluga beluga_ros beluga_amcl beluga_system_tests beluga_vdb"
fi
# packages included in case of jazzy or lyrical
if [ "${ROS_DISTRO}" = "jazzy" ] || [ "${ROS_DISTRO}" = "lyrical" ]; then
    ROS_PACKAGES="beluga beluga_ros beluga_amcl beluga_system_tests beluga_vdb beluga_estimation beluga_estimation_ros"
fi

source /opt/ros/${ROS_DISTRO}/setup.sh

if [ "${CMAKE_EXTRA_ARGS}" != "" ]; then
    COLCON_EXTRA_ARGS="${COLCON_EXTRA_ARGS} --cmake-args ${CMAKE_EXTRA_ARGS}"
fi
colcon build --packages-up-to ${ROS_PACKAGES} --event-handlers=console_cohesion+ --symlink-install --mixin ccache ${COLCON_EXTRA_ARGS}
echo ${ROS_PACKAGES} |
    xargs -n1 echo |
    # NOTE: `-Wno-gnu-zero-variadic-macro-arguments` is needed due to
    # https://github.com/google/googletest/issues/2650, fixed in 1.11 but not backported to 1.10.
    xargs -I{} run-clang-tidy \
        -j=4 \
        -fix \
        -extra-arg='-Wno-gnu-zero-variadic-macro-arguments' \
        -p=./build/{} \
        ${PWD}/src/.*

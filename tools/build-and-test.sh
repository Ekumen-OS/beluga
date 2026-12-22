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

# Run tests and generate code coverage report.

[[ -z "${WITHIN_DEV}" ]] && echo -e "\033[1;33mWARNING: Try running this script inside the development container if you experience any issues.\033[0m"

SCRIPT_PATH=$(dirname "$(readlink -f "$0")")

set -o errexit

CMAKE_EXTRA_ARGS=""
COLCON_EXTRA_ARGS=""

if [ "${ROS_DISTRO}" != "rolling" ]; then
    ROS_PACKAGES="beluga beluga_ros beluga_amcl beluga_example beluga_system_tests beluga_tutorial"
    CPP_PACKAGES="beluga beluga_ros beluga_amcl beluga_system_tests"
    # beluga_vdb is not supported in humble
    if [ "${ROS_DISTRO}" != "humble" ]; then
        ROS_PACKAGES="${ROS_PACKAGES} beluga_vdb"
        CPP_PACKAGES="${CPP_PACKAGES} beluga_vdb"
    fi
    # Only for jazzy and lyrical include beluga_estimation and beluga_estimation_ros
    if [ "${ROS_DISTRO}" = "jazzy" ] || [ "${ROS_DISTRO}" = "lyrical" ]; then
        ROS_PACKAGES="${ROS_PACKAGES} beluga_estimation beluga_estimation_ros beluga_python"
        CPP_PACKAGES="${CPP_PACKAGES} beluga_estimation beluga_estimation_ros"
    fi
else
    # rolling doesn't include benchmark and example
    ROS_PACKAGES="beluga beluga_ros beluga_amcl beluga_system_tests beluga_vdb beluga_tutorial"
    CPP_PACKAGES="beluga beluga_ros beluga_amcl beluga_system_tests beluga_vdb"
fi

if [ "${CMAKE_EXTRA_ARGS}" != "" ]; then
    COLCON_EXTRA_ARGS="${COLCON_EXTRA_ARGS} --cmake-args ${CMAKE_EXTRA_ARGS}"
fi

source /opt/ros/${ROS_DISTRO}/setup.sh

echo ::group::Release Build
colcon build \
    --event-handlers console_cohesion+ \
    --packages-up-to ${ROS_PACKAGES} \
    --symlink-install \
    --mixin \
        build-testing-on \
        ccache \
        release \
    --cmake-force-configure \
    ${COLCON_EXTRA_ARGS}
echo ::endgroup::


echo ::group::Debug Build
colcon build \
    --packages-up-to ${ROS_PACKAGES} \
    --event-handlers console_cohesion+ \
    --symlink-install \
    --mixin \
        build-testing-on \
        ccache \
        coverage-gcc \
        coverage-pytest \
        debug \
    --cmake-force-configure \
    ${COLCON_EXTRA_ARGS}
echo ::endgroup::

LCOV_CONFIG_PATH=${SCRIPT_PATH}/../.lcovrc

# colcon-lcov-result can report success after an individual LCOV command fails.
mkdir -p log
run_lcov_result() {
    local log_base
    log_base=$(mktemp -d log/lcov-check.XXXXXX) || return 1
    if ! colcon lcov-result --log-base "${log_base}" \
        --event-handlers event_log+ \
        "$@"; then
        echo "ERROR: LCOV report generation failed; see ${log_base}/latest_lcov-result" >&2
        return 1
    fi

    local log="${log_base}/latest_lcov-result"
    local package
    if [[ ! -f "${log}/events.log" || ! -f "${log}/logger_all.log" ]]; then
        echo "ERROR: LCOV capture logs are missing; see ${log}" >&2
        return 1
    fi
    for package in ${CPP_PACKAGES}; do
        if ! grep -Fq "(${package}) CommandEnded: {'returncode': 0}" "${log}/events.log"; then
            echo "ERROR: LCOV capture failed or did not run for ${package}; see ${log}" >&2
            return 1
        fi
    done
    if grep -E " CommandEnded: \\{'returncode': -?[1-9][0-9]*\\}" "${log}/events.log"; then
        echo "ERROR: An LCOV capture command failed; see ${log}" >&2
        return 1
    fi
    if grep -F "ERROR:colcon.colcon_lcov_result" "${log}/logger_all.log"; then
        echo "ERROR: LCOV report generation failed; see ${log}" >&2
        return 1
    fi
}

echo ::group::Test
run_lcov_result \
    --initial \
    --lcov-config-file ${LCOV_CONFIG_PATH} \
    --packages-select ${CPP_PACKAGES}
colcon test \
    --packages-select ${ROS_PACKAGES} \
    --event-handlers console_cohesion+ \
    --return-code-on-test-failure \
    --mixin coverage-pytest
echo ::endgroup::

echo ::group::Generate code coverage results
LCOV_EXTRA_ARGS=()
if [ "${ROS_DISTRO}" != "humble" ]; then
    # LCOV 2 can abort on negative counters; Humble's LCOV does not support this option.
    # https://github.com/colcon/colcon-lcov-result/issues/39
    # https://github.com/linux-test-project/lcov/issues/272
    LCOV_EXTRA_ARGS=(--lcov-args --ignore-errors negative)
fi
run_lcov_result \
    --packages-select ${CPP_PACKAGES} \
    --lcov-config-file ${LCOV_CONFIG_PATH} \
    "${LCOV_EXTRA_ARGS[@]}"
colcon coveragepy-result \
    --packages-select ${ROS_PACKAGES} \
    --coverage-report-args -m
echo ::endgroup::

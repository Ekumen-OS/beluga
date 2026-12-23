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

"""Tests for the odometry benchmark."""

import numpy as np
import pytest

from benchmark import check_coverage, resample

REFERENCE = np.array([[50.0], [55.0], [60.0]])


def make_estimate(*stamps):
    """Return an estimate with the given stamps as its only column."""
    return np.concatenate(stamps)[:, None]


def test_check_coverage_accepts_dense_estimate():
    check_coverage(make_estimate(np.arange(49.0, 61.0, 0.02)), REFERENCE)


def test_check_coverage_ignores_gaps_outside_reference():
    dense = np.arange(49.95, 60.05, 0.02)
    check_coverage(make_estimate([0.0], dense, [100.0]), REFERENCE)


@pytest.mark.parametrize(
    "stamps",
    [
        pytest.param([[0.0, 100.0]], id="no_samples_inside"),
        pytest.param([[0.0], np.arange(53.0, 61.0, 0.02)], id="gap_at_start"),
        pytest.param([np.arange(49.0, 57.0, 0.02), [100.0]], id="gap_at_end"),
        pytest.param(
            [np.arange(49.0, 54.0, 0.02), np.arange(56.0, 61.0, 0.02)],
            id="gap_in_middle",
        ),
        pytest.param([np.arange(51.0, 61.0, 0.02)], id="starts_after_reference"),
        pytest.param([np.arange(49.0, 59.0, 0.02)], id="ends_before_reference"),
    ],
)
def test_check_coverage_rejects_missing_data(stamps):
    with pytest.raises(RuntimeError, match="does not cover reference"):
        check_coverage(make_estimate(*stamps), REFERENCE)


def test_resample_handles_half_turn_and_opposite_quaternions():
    estimate = np.array(
        [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            [1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [2.0, 2.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0],
        ]
    )
    poses = resample(estimate, np.array([0.5, 1.5]))
    assert np.allclose(poses[:, 1], [0.5, 1.5])
    # Halfway through the half turn, then constant heading.
    assert np.allclose(np.abs(poses[0, 4:8]), [0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)])
    assert np.allclose(np.abs(poses[1, 4:8]), [0.0, 0.0, 1.0, 0.0])

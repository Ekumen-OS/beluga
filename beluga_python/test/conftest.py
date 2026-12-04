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

"""Pytest configuration and common fixtures for beluga_python tests."""

import pytest


@pytest.fixture
def identity_se2():
    """Return an identity pose array in SE(2) ambient representation.

    The ambient representation follows the Sophus memory layout:
    `[cos(theta), sin(theta), x, y]` (size 4).
    The tangent space representation is the Lie algebra se(2):
    `[v_x, v_y, omega]` (size 3).

    For the identity pose where theta = 0, x = 0, y = 0:
    cos(0) = 1.0, sin(0) = 0.0, x = 0.0, y = 0.0,
    resulting in the unit representation array: [1.0, 0.0, 0.0, 0.0].
    """
    import numpy as np

    return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

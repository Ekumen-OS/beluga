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

from datetime import datetime, timezone
from beluga_python.core import Identifier
from beluga_python.variables import (
    EuclideanVariable,
    Euclidean2Variable,
    Euclidean3Variable,
    SE2Variable,
)


def test_variables():
    t0 = datetime(2026, 1, 1, 0, 0, 0, tzinfo=timezone.utc)

    e_var = EuclideanVariable(Identifier("pos5", t0), 5)
    assert e_var.Id().name == "pos5"
    assert e_var.Manifold().AmbientSize() == 5
    assert e_var.Manifold().TangentSize() == 5

    e2_var = Euclidean2Variable(Identifier("pos2", t0))
    assert e2_var.Manifold().AmbientSize() == 2
    assert e2_var.Manifold().TangentSize() == 2

    e3_var = Euclidean3Variable(Identifier("pos3", t0))
    assert e3_var.Manifold().AmbientSize() == 3
    assert e3_var.Manifold().TangentSize() == 3

    se2_var = SE2Variable(Identifier("pose", t0))
    assert se2_var.Manifold().AmbientSize() == 4
    assert se2_var.Manifold().TangentSize() == 3

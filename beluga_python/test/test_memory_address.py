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
from beluga_python.core import DynamicBayesianNetwork, Identifier
from beluga_python.manifolds import SE2Manifold
from beluga_python.variables import SE2Variable


def test_shared_ptr_address_consistency():
    var_id = Identifier("robot_pose", datetime(2026, 1, 1, tzinfo=timezone.utc))
    var = SE2Variable(var_id)
    addr1 = var.Address()
    assert isinstance(addr1, int)

    dbn = DynamicBayesianNetwork()
    success = dbn.Add(var)
    assert success is True

    retrieved_var = dbn.GetVariable(var.Id())
    assert retrieved_var is not None
    assert retrieved_var.Address() == addr1


def test_manifold_singleton_address():
    var_id = Identifier("robot_pose_2", datetime(2026, 1, 1, tzinfo=timezone.utc))
    var = SE2Variable(var_id)
    manifold = var.Manifold()
    singleton = SE2Manifold.Instance()

    assert isinstance(manifold.Address(), int)
    assert isinstance(singleton.Address(), int)
    assert singleton.Address() == manifold.Address()

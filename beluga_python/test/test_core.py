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
import pytest
from beluga_python.common import FailureError
from beluga_python.core import (
    DynamicBayesianNetwork,
    Estimate,
    EstimateStore,
    GraphvizDumper,
    Identifier,
    ValueDouble,
)
from beluga_python.variables import Euclidean2Variable


def test_identifier_and_value():
    t0 = datetime(2026, 1, 1, 0, 0, 0, tzinfo=timezone.utc)
    id1 = Identifier("x", t0)
    id2 = Identifier("x", t0)
    assert id1 == id2
    assert hash(id1) == hash(id2)
    assert "x@" in repr(id1)

    val = ValueDouble(id1, 42.5)
    assert val.GetData() == 42.5
    assert val.Id() == id1


def test_dbn_variable_and_constraint_lifecycle():
    dbn = DynamicBayesianNetwork()
    t1 = datetime(2026, 1, 1, 1, 0, 0, tzinfo=timezone.utc)
    t2 = datetime(2026, 1, 1, 2, 0, 0, tzinfo=timezone.utc)

    v1_id = Identifier("robot", t1)
    v2_id = Identifier("robot", t2)

    v1 = Euclidean2Variable(v1_id)
    v2 = Euclidean2Variable(v2_id)

    assert dbn.Add(v1) is True
    assert dbn.Add(v2) is True

    retrieved_v1 = dbn.GetVariable(v1_id)
    assert retrieved_v1 is not None
    assert retrieved_v1.Id() == v1_id

    latest_var = dbn.GetLatestVariable("robot")
    assert latest_var is not None
    assert latest_var.Id() == v2_id

    vars_list = dbn.GetVariables()
    assert len(vars_list) == 2

    dumper = GraphvizDumper()
    dot_str = dumper.Dump(dbn)
    assert "digraph" in dot_str
    assert "robot" in dot_str

    # Removal
    assert dbn.RemoveVariable(v1_id) is True
    assert dbn.GetVariable(v1_id) is None
    assert len(dbn.GetVariables()) == 1

    dbn.Clear()
    assert len(dbn.GetVariables()) == 0


def test_dbn_add_reports_cpp_errors():
    dbn = DynamicBayesianNetwork()
    variable = Euclidean2Variable(Identifier("robot"))
    dbn.Add(variable)

    with pytest.raises(FailureError) as exc_info:
        dbn.Add(variable)

    assert exc_info.value.code.name == "kFailure"


def test_python_estimate_errors_propagate_from_distribution_override():
    class FailingEstimate(Estimate):
        def DoGetDistribution(self):
            raise RuntimeError('distribution callback failed')

    with pytest.raises(RuntimeError, match='distribution callback failed'):
        FailingEstimate().GetDistribution()


def test_estimate_store_exact_and_semantic():
    store = EstimateStore()
    assert store.Size() == 0

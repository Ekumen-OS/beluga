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
from beluga_python.common import ResetOnUseWrapper
from beluga_python.core import (
    Constraint,
    DynamicBayesianNetwork,
    DynamicBayesianNetworkVisitor,
    EphemeralProxy,
    Identifier,
    ValueDouble,
    Variable,
)
from beluga_python.variables import Euclidean2Variable


def test_reset_on_use_invalidation():
    raw_data = {"key": "value"}
    wrapper = ResetOnUseWrapper(raw_data)
    assert wrapper.IsValid() is True
    assert wrapper.Data() == raw_data

    wrapper.Reset()
    assert wrapper.IsValid() is False
    with pytest.raises(RuntimeError):
        wrapper.Data()

    # Test consume
    wrapper2 = ResetOnUseWrapper("ephemeral_token")
    assert wrapper2.Consume() == "ephemeral_token"
    assert wrapper2.IsValid() is False
    with pytest.raises(RuntimeError):
        wrapper2.Data()


class CollectingVisitor(DynamicBayesianNetworkVisitor):
    def __init__(self, expected_id):
        """Initialize the visitor with an expected identifier."""
        super().__init__()
        self.expected_id = expected_id
        self.collected = []

    def VisitVariable(self, variable):
        """Collect the visited variable."""
        # During the visitor callback, accessing variable data is valid
        assert variable.IsValid() is True
        assert variable.Id() == self.expected_id
        assert not hasattr(variable, "Data")
        # Assert type preservation (proxy forwards class correctly)
        assert isinstance(variable, Euclidean2Variable)
        assert isinstance(variable, Variable)
        self.collected.append(variable)


def test_visitor_callback_data_reuse_fails():
    dbn = DynamicBayesianNetwork()
    v_id = Identifier("v1", datetime(2026, 1, 1, tzinfo=timezone.utc))
    var = Euclidean2Variable(v_id)
    dbn.Add(var)

    visitor = CollectingVisitor(v_id)
    has_cycle = dbn.Accept(visitor)
    assert has_cycle is False
    assert len(visitor.collected) == 1

    stale_var = visitor.collected[0]
    assert stale_var.IsValid() is False

    # Outside accept, attempting to call methods on the captured variable must fail
    with pytest.raises(RuntimeError):
        stale_var.Manifold()

    with pytest.raises(RuntimeError):
        stale_var.Id()

    with pytest.raises(RuntimeError):
        stale_var.Address()


@pytest.mark.parametrize(
    "visit,node_type,extra_args",
    [
        (DynamicBayesianNetworkVisitor.VisitVariable, Euclidean2Variable, ()),
        (DynamicBayesianNetworkVisitor.VisitConstraint, Constraint, ()),
        (DynamicBayesianNetworkVisitor.VisitValue, ValueDouble, (2.0,)),
    ],
    ids=["variable", "constraint", "value"],
)
def test_visitor_forwards_concrete_type(visit, node_type, extra_args):
    class TaggedNode(node_type):
        def label(self):
            """Return a label through a subclass-only method."""
            return self.Id().name

    class Visitor(DynamicBayesianNetworkVisitor):
        def check_type(self, node):
            """Inspect the forwarded object while the callback is active."""
            # The proxy reports the target class to Python-level type checks.
            assert node.__class__ is TaggedNode
            assert isinstance(node, TaggedNode)
            self.label = node.label()
            # The runtime object remains a proxy so it can enforce invalidation.
            assert type(node) is EphemeralProxy

        VisitVariable = VisitConstraint = VisitValue = check_type

    visitor = Visitor()
    visit(visitor, TaggedNode(Identifier("sample"), *extra_args))
    assert visitor.label == "sample"

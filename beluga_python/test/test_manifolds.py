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

import numpy as np
import pytest
from beluga_python.common import contiguous_slice
from beluga_python.core import Distribution, Manifold
from beluga_python.manifolds import (
    EuclideanManifold,
    Euclidean2Manifold,
    Euclidean3Manifold,
    ProductManifold,
    SE2Manifold,
)


class PythonManifold(Manifold):
    def AmbientSize(self):
        """Return the ambient dimension."""
        return 2

    def TangentSize(self):
        """Return the tangent dimension."""
        return 2

    def Plus(self, lhs, rhs, result):
        """Write the manifold plus result."""
        assert lhs.flags.writeable is False
        assert rhs.flags.writeable is False
        result[:] = lhs + rhs

    def Minus(self, lhs, rhs, result):
        """Write the manifold minus result."""
        result[:] = lhs - rhs

    def LiftAmbient(self, sub_ambient, dims, full_ambient):
        """Lift a sub-manifold value into the ambient space."""
        assert type(dims).__name__ == "LazyObjectView"
        assert len(dims) == 1
        assert dims[0] == contiguous_slice.Span(1, 1)
        assert list(dims) == [contiguous_slice.Span(1, 1)]
        self.saved_dims = dims
        full_ambient[:] = 0.0
        start = dims[0].start
        end = dims[0].end
        full_ambient[start:end] = sub_ambient


class PythonDistribution(Distribution):
    def DomainSize(self):
        """Return the distribution domain size."""
        return 2

    def ComputeMean(self, mean):
        """Write the distribution mean."""
        mean[:] = [1.0, 2.0]

    def ComputeCovariance(self, covariance):
        """Write the distribution covariance."""
        covariance[:] = np.eye(2)

    def LogProbability(self, value):
        """Return the log probability of a value."""
        return -float(np.dot(value, value))


def test_python_overrides_receive_view_adapters():
    manifold = PythonManifold()
    lhs = np.array([1.0, 2.0])
    rhs = np.array([0.5, -0.5])
    np.testing.assert_allclose(Manifold.Plus(manifold, lhs, rhs), [1.5, 1.5])

    plus_out = np.zeros(2)
    assert Manifold.Plus(manifold, lhs, rhs, plus_out) is plus_out
    np.testing.assert_allclose(plus_out, [1.5, 1.5])

    np.testing.assert_allclose(
        Manifold.LiftAmbient(manifold, np.array([3.0]), [contiguous_slice.Span(1, 1)]),
        [0.0, 3.0],
    )

    with pytest.raises(RuntimeError, match="invalid view data"):
        len(manifold.saved_dims)

    lift_out = np.zeros(2)
    assert (
        Manifold.LiftAmbient(
            manifold, np.array([3.0]), [contiguous_slice.Span(1, 1)], lift_out
        )
        is lift_out
    )
    np.testing.assert_allclose(lift_out, [0.0, 3.0])

    distribution = PythonDistribution()
    np.testing.assert_allclose(Distribution.ComputeMean(distribution), [1.0, 2.0])
    np.testing.assert_allclose(Distribution.ComputeCovariance(distribution), np.eye(2))

    mean_out = np.zeros(2)
    covariance_out = np.zeros((2, 2))
    assert Distribution.ComputeMean(distribution, mean_out) is mean_out
    assert (
        Distribution.ComputeCovariance(distribution, covariance_out) is covariance_out
    )
    np.testing.assert_allclose(mean_out, [1.0, 2.0])
    np.testing.assert_allclose(covariance_out, np.eye(2))


def test_lift_ambient_rejects_undersized_out_before_writing():
    manifold = Euclidean2Manifold.Instance()
    storage = np.array([17.0, 23.0])
    out = storage[:1]

    with pytest.raises(ValueError, match="out shape"):
        manifold.LiftAmbient(np.array([3.0]), [contiguous_slice.Span(0, 1)], out=out)

    np.testing.assert_array_equal(storage, [17.0, 23.0])


def test_se2_manifold_plus_minus(identity_se2):
    se2 = SE2Manifold.Instance()
    assert se2.AmbientSize() == 4
    assert se2.TangentSize() == 3

    # Tangent vector: dx = 1.0, dy = 2.0, dtheta = 0.5
    tangent = np.array([1.0, 2.0, 0.5], dtype=np.float64)

    # Identity plus tangent
    pose = se2.Plus(identity_se2, tangent)
    assert pose.shape == (4,)

    # Subtract pose minus identity should recover tangent
    recovered_tangent = se2.Minus(pose, identity_se2)
    np.testing.assert_allclose(recovered_tangent, tangent, rtol=1e-6, atol=1e-6)

    # Test in-place preallocated buffer write for Plus
    pose_out = np.zeros(4, dtype=np.float64)
    ret_pose = se2.Plus(identity_se2, tangent, pose_out)
    assert ret_pose is pose_out
    np.testing.assert_allclose(pose_out, pose, rtol=1e-6, atol=1e-6)

    # Test in-place preallocated buffer write for Minus
    tan_out = np.zeros(3, dtype=np.float64)
    ret_tan = se2.Minus(pose, identity_se2, tan_out)
    assert ret_tan is tan_out
    np.testing.assert_allclose(tan_out, tangent, rtol=1e-6, atol=1e-6)


def test_euclidean_manifold():
    # Dynamic Euclidean manifold
    e4 = EuclideanManifold(4)
    assert e4.AmbientSize() == 4
    assert e4.TangentSize() == 4

    x = np.array([1.0, 2.0, 3.0, 4.0], dtype=np.float64)
    dx = np.array([0.5, -0.5, 1.0, -1.0], dtype=np.float64)
    y = e4.Plus(x, dx)
    np.testing.assert_allclose(y, [1.5, 1.5, 4.0, 3.0])

    diff = e4.Minus(y, x)
    np.testing.assert_allclose(diff, dx)

    # Preallocated in-place write
    out_buf = np.zeros(4, dtype=np.float64)
    ret = e4.Plus(x, dx, out_buf)
    assert ret is out_buf
    np.testing.assert_allclose(out_buf, y)

    # Static 2D and 3D singletons
    e2 = Euclidean2Manifold.Instance()
    assert e2.AmbientSize() == 2
    assert e2.TangentSize() == 2

    e3 = Euclidean3Manifold.Instance()
    assert e3.AmbientSize() == 3
    assert e3.TangentSize() == 3


def test_product_manifold():
    se2 = SE2Manifold.Instance()
    e2 = Euclidean2Manifold.Instance()

    prod = ProductManifold([se2, e2])
    assert prod.NumSubManifolds() == 2
    assert prod.AmbientSize() == 6
    assert prod.TangentSize() == 5

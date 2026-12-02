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
from beluga_python.common import (
    BelugaError,
    BusyError,
    Code,
    Disjoint,
    Error,
    FailureError,
    InterruptedError,
    RandomNumberGenerator,
    RandomNumberGenerator32,
    TimeInterval,
    TimeoutError,
    contiguous_slice,
)


def test_error_codes_and_chaining():
    err_default = Error()
    assert err_default.GetCode() == Code.kFailure

    err_busy = Error(Code.kBusy)
    assert err_busy.GetCode() == Code.kBusy

    err_desc = Error("Something failed")
    assert err_desc.GetCode() == Code.kFailure
    assert err_desc.GetDescription() == "Something failed"

    err_timeout = Error(Code.kTimeout, "Operation timed out")
    assert err_timeout.GetCode() == Code.kTimeout
    assert err_timeout.GetDescription() == "Operation timed out"

    assert err_timeout.GetCause() is None
    assert err_timeout.GetSideEffects() == []

    err1 = Error(Code.kInterrupted, "Interrupted task")
    err2 = Error(Code.kInterrupted, "Interrupted task")
    assert err1 == err2
    assert "INTERRUPTED" in repr(err1)


def test_error_exceptions():
    assert issubclass(BelugaError, RuntimeError)
    assert issubclass(BusyError, BelugaError)
    assert issubclass(InterruptedError, BelugaError)
    assert issubclass(TimeoutError, BelugaError)
    assert issubclass(FailureError, BelugaError)

    err_busy = Error(Code.kBusy, "Resource locked")
    with pytest.raises(BusyError) as exc_info:
        err_busy.RaiseException()
    assert exc_info.value.code == Code.kBusy
    assert exc_info.value.description == "Resource locked"

    err_timeout = Error(Code.kTimeout, "Deadline reached")
    with pytest.raises(TimeoutError) as exc_info:
        err_timeout.RaiseException()
    assert exc_info.value.code == Code.kTimeout
    assert exc_info.value.description == "Deadline reached"


def test_contiguous_slice():
    s1 = contiguous_slice.From(2)
    assert s1.start == 2
    assert s1.end is None

    s2 = contiguous_slice.Until(5)
    assert s2.start is None
    assert s2.end == 5

    s3 = contiguous_slice.Span(1, 3)
    assert s3.start == 1
    assert s3.end == 4

    s_a = contiguous_slice.Span(0, 2)  # [0, 2)
    s_b = contiguous_slice.Span(2, 2)  # [2, 4)
    assert Disjoint([s_a, s_b]) is True

    s_c = contiguous_slice.Span(1, 2)  # [1, 3)
    assert Disjoint([s_a, s_c]) is False

    s_default = contiguous_slice()
    assert s_default.start is None
    assert s_default.end is None
    assert "contiguous_slice" in repr(s3)


def test_time_interval():
    t1 = datetime(2026, 1, 1, 0, 0, 0, tzinfo=timezone.utc)
    t2 = datetime(2026, 1, 1, 12, 0, 0, tzinfo=timezone.utc)
    t3 = datetime(2026, 1, 2, 0, 0, 0, tzinfo=timezone.utc)

    interval_closed = TimeInterval.Closed(t1, t3)
    assert interval_closed.Contains(t1) is True
    assert interval_closed.Contains(t2) is True
    assert interval_closed.Contains(t3) is True
    assert interval_closed.Contains(datetime(2026, 1, 3, tzinfo=timezone.utc)) is False

    interval_open = TimeInterval.Open(t1, t3)
    assert interval_open.Contains(t1) is False
    assert interval_open.Contains(t2) is True
    assert interval_open.Contains(t3) is False

    interval_right_open = TimeInterval.RightOpen(t1, t3)
    assert interval_right_open.Contains(t1) is True
    assert interval_right_open.Contains(t2) is True
    assert interval_right_open.Contains(t3) is False

    interval_left_open = TimeInterval.LeftOpen(t1, t3)
    assert interval_left_open.Contains(t1) is False
    assert interval_left_open.Contains(t2) is True
    assert interval_left_open.Contains(t3) is True

    interval_between = TimeInterval.Between(t1, t3)
    assert interval_between.Contains(t2) is True

    interval_from = TimeInterval.From(t1)
    assert interval_from.Contains(t1) is True
    assert interval_from.Contains(datetime(2025, 1, 1, tzinfo=timezone.utc)) is False

    interval_until = TimeInterval.Until(t3)
    assert interval_until.Contains(t2) is True
    assert interval_until.Contains(datetime(2027, 1, 1, tzinfo=timezone.utc)) is False


def test_random_number_generator():
    rng1 = RandomNumberGenerator(42)
    rng2 = RandomNumberGenerator(42)

    vals1 = [rng1() for _ in range(10)]
    vals2 = [rng2() for _ in range(10)]
    assert vals1 == vals2

    assert RandomNumberGenerator.Min() == 0
    assert rng1.Min() == 0
    assert RandomNumberGenerator.Max() > 0

    rng32_1 = RandomNumberGenerator32(100)
    rng32_2 = RandomNumberGenerator32(100)
    assert [rng32_1() for _ in range(5)] == [rng32_2() for _ in range(5)]
    assert RandomNumberGenerator32.Min() == 0
    assert RandomNumberGenerator32.Max() > 0

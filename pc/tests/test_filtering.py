import math

import pytest

from htracker.config import FilterConfig
from htracker.filtering import ErrorFilter, nose_to_error


def feed(f, values, dt=1 / 60):
    out = None
    for i, (x, y) in enumerate(values):
        out = f.update(x, y, i * dt)
    return out


def test_nose_to_error():
    assert nose_to_error(0.5, 0.5) == (0.0, 0.0)
    assert nose_to_error(1.0, 0.0) == (1.0, -1.0)


def test_converges_to_constant_input():
    out = feed(ErrorFilter(FilterConfig()), [(0.3, -0.2)] * 400)
    assert out == pytest.approx((0.3, -0.2), abs=1e-3)


def test_median_rejects_isolated_spike():
    f = ErrorFilter(FilterConfig(median_n=5))
    feed(f, [(0.1, 0.1)] * 60)
    out = f.update(0.9, 0.9, 60 / 60)
    assert out[0] < 0.15


def test_output_always_in_range():
    f = ErrorFilter(FilterConfig(max_step=2.0))
    for i in range(100):
        out = f.update(5.0 if i % 2 else -5.0, 3.0, i / 60)
        assert -1.0 <= out[0] <= 1.0 and -1.0 <= out[1] <= 1.0


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_non_finite_input_is_dropped(bad):
    f = ErrorFilter(FilterConfig())
    feed(f, [(0.2, 0.2)] * 10)
    assert f.update(bad, 0.0, 1.0) is None
    assert f.update(0.2, 0.2, 1.0 + 1 / 60) is not None


def test_deadband():
    out = feed(ErrorFilter(FilterConfig(deadband=0.05, lead_s=0.0)), [(0.03, -0.04)] * 200)
    assert out == (0.0, 0.0)


def test_rate_limit_per_frame():
    f = ErrorFilter(FilterConfig(max_step=0.1, median_n=1, filt_min=1.0, filt_max=1.0,
                                 lead_s=0.0))
    f.update(0.0, 0.0, 0.0)
    out = f.update(0.9, 0.0, 1 / 60)
    assert out[0] == pytest.approx(0.1)


def test_reset_forgets_previous_face():
    f = ErrorFilter(FilterConfig())
    feed(f, [(-0.8, 0.0)] * 100)
    f.reset()
    assert f.update(0.6, 0.0, 10.0)[0] == pytest.approx(0.6)


def test_uses_frame_timestamps_not_wall_clock():
    seq = [(0.01 * i, 0.0) for i in range(30)]
    assert feed(ErrorFilter(FilterConfig()), seq) == feed(ErrorFilter(FilterConfig()), seq)

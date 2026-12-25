"""A hand held over each half of a grid mounted all eight ways: the tool names the flips that fix it."""
import itertools

import numpy as np
import pytest
from check_tof import covered, verdict


def scene(half, rng):
    """What the sensor sees, right way round: a wall, some zones without a target, a hand."""
    d = 1.5 + rng.normal(0, 0.02, (8, 8))
    d[rng.random((8, 8)) < 0.1] = np.nan
    n = rng.integers(3, 6)
    if half == 'top':
        d[:n] = 0.1
    elif half == 'left':
        d[:, :n] = 0.1
    d[rng.random((8, 8)) < 0.05] = np.nan
    return d.astype(np.float32)


def seen(d, wrong_x, wrong_y, turned):
    d = d.T if turned else d
    return d[::-1 if wrong_y else 1, ::-1 if wrong_x else 1]


@pytest.mark.parametrize('wrong_x, wrong_y, turned, fx, fy', itertools.product((False, True), repeat=5))
def test_every_mounting(wrong_x, wrong_y, turned, fx, fy):
    rng = np.random.default_rng(1)
    for _ in range(50):
        view = [seen(scene(h, rng), wrong_x, wrong_y, turned) for h in (None, 'top', 'left')]
        got = verdict(covered(view[0], view[1]), covered(view[0], view[2]), fx, fy)
        assert got == (None if turned else (fx != wrong_x, fy != wrong_y))


def test_unclear_hands():
    clear = np.full((8, 8), np.nan)
    assert covered(clear, clear) is None
    assert covered(clear, np.full((8, 8), 0.1)) is None  # over everything
    middle = clear.copy()
    middle[2:6, 2:6] = 0.1
    assert covered(clear, middle) is None

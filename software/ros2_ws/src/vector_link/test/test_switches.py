import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from vector_link.geo import distance  # noqa: E402
from vector_link.switches import Switches  # noqa: E402


def test_start_up_position_is_no_command_except_an_estop():
    s = Switches()
    assert not s.update('sentinel', True) and not s.update('estop', False)
    assert s.due(0) == []
    s = Switches()
    assert s.update('estop', True)
    assert s.due(0) == [('estop', True)]


def test_asks_until_answered():
    s = Switches()
    s.update('sentinel', False)
    s.update('sentinel', True)
    assert s.due(0) == [('sentinel', True)] and s.due(0.2) == []
    assert s.due(0.6) == [('sentinel', True)]
    s.answered('sentinel', True, False)  # refused: still standing up
    assert s.due(1.2) == [('sentinel', True)]
    s.answered('sentinel', True, True)
    assert s.due(5) == []


def test_a_refused_wake_is_not_repeated():
    s = Switches()
    s.update('sentinel', True)
    s.update('sentinel', False)
    assert s.due(0) == [('sentinel', False)]
    s.answered('sentinel', False, False)
    assert s.due(5) == []


def test_estop_repeats_while_on_and_releases_once():
    s = Switches()
    s.update('estop', True)
    assert s.due(0)
    s.answered('estop', True, True)
    assert s.due(0.6) == [] and s.due(1.1) == [('estop', True)]
    s.update('estop', False)
    s.answered('estop', True, True)  # a late answer to the old request
    assert s.due(1.2) == [('estop', False)]
    s.answered('estop', False, True)
    assert s.due(9) == []


def test_distance():
    assert abs(distance(44.4268, 26.1025, 44.4269, 26.1026) - 13.66) < 0.05

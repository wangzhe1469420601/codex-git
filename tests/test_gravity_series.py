import pytest
from tools.gravity_series import design, preview, target, HOLDOUT, PILOT, EXPANSION, plan, from_ticks
from collections import Counter


def test_design():
    entries = list(design())
    assert len(entries) == len(set(entries)) == 72
    assert set(PILOT + EXPANSION).isdisjoint(HOLDOUT)
    assert set(Counter((c,d) for c,_,d in entries).values()) == {3}


@pytest.mark.parametrize("distance",[20,40])
def test_paths(distance):
    for start,goal,drive in preview(distance):
        assert plan(start,"movej",dict(q=from_ticks(goal)),drive=drive)[-1]["targets"]==goal
        assert sum(start[1:3]) == sum(goal[1:3])
        assert start[0]==goal[0] and start[5]==goal[5]


def test_approach():
    p = [2049,2098,2002,2006,2661,2510]
    g = [2047,2091,2005,1983,2659,2514]
    with pytest.raises(ValueError,match="side"):
        target(p,g,'322',1,False)
    with pytest.raises(ValueError,match="condition"):
        target(p,g,'221',1,True)

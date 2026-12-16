import numpy as np
import pytest
from tools.iterative_fit import evaluate, fit
from tools.repeat_path import update


def test_offset_not_counted_twice():
    rows = [dict(axis=11, file=str(i), u=u, b0=-8, b1=-8, error=0, target=[2048]*6)
            for i,u in enumerate([10,-10,20,-20]*4)]
    evaluate(rows,False)
    assert all(r["candidate"] == 0 for r in rows)


def test_mirrored_and_sparse():
    rows = [dict(axis=j,file=str(i),u=u*s,b0=0,b1=4*s,error=-4*s,target=[2048]*6)
            for i,u in enumerate([10,-10,20,-20]*4) for j,s in ((12,1),(13,-1))]
    rows.append(dict(axis=14,file="single",u=10))
    evaluate(rows,True)
    assert "candidate" not in rows[-1]
    assert all(r["candidate"] == (4 if r["axis"]==12 else -4) for r in rows[:-1])


def test_robust_fit():
    assert abs(fit([[1]]*10,[4]*9+[90])([1])-4)<0.3


def test_learning():
    np.testing.assert_allclose(update([1,-1],[2,-2]),[0,0])
    with pytest.raises(ValueError):
        update([0],[1,2])

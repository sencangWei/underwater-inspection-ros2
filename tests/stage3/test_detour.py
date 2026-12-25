import sys
from pathlib import Path
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from dwb_shadow.detour import route


def test_detour_both_sides_and_sealed():
    for sign in (1,-1):
        cells=np.full((35,35),255,'u1')
        cells[16:19, :20 if sign==1 else 35] = 254
        if sign==-1:
            cells[16:19,:15]=255
        original=cells.copy()
        path=route(cells,(5,17),(29,17))
        assert path[0]==(5,17) and path[-1]==(29,17)
        assert all(sign*(y-17)>0 for x,y in path if x==17)
        assert all(cells[a,y]!=254 and cells[x,b]!=254 for (a,b),(x,y) in zip(path,path[1:]))
        np.testing.assert_array_equal(original,cells)
        cells[17,:]=254
        assert not route(cells,(5,17),(29,17))


def test_detour_never_squeezes_diagonal_gap():
    cells=np.full((8,8),254,'u1')
    np.fill_diagonal(cells,0)
    assert not route(cells,(0,0),(7,7))


def test_switch_cost_yields_to_new_blockage():
    cells=np.full((50,51),255,'u1')
    cells[20:30,19:32]=254
    for side in (1,-1):
        path=route(cells,(6,25),(44,25),side)
        assert all(side*(y-25)>0 for x,y in path if x==25)
    cells[24,31:]=254
    path=route(cells,(6,25),(44,25),1)
    assert path and all(y<19 for x,y in path if x==24)

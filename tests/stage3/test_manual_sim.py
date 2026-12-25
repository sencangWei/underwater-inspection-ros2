import numpy as np
from manual_sim import advance

def test_manual_limits():
    p=np.array([0.,0.,2.5,0.])
    q=advance(p,p,[1,0,0,0],.1,False)
    assert 0<q[0]<=.012 and q[2]==2.5
    assert np.allclose(advance(q,p,[0]*4,.1,True),p)
    assert advance(p,p,[0,1,-1,1],.1,False)[1]>0
    for _ in range(100):
        q=advance(q,p,[1,0,0,0],.1,False)
    assert q[0]<=.15

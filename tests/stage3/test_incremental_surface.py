from pathlib import Path
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from reconstruct_stereo_surface import View, map_from_views
from replay_incremental_surface import IncrementalSurface


def plane(tick, x, epoch='session-one'):
    return View(tick,np.array([x,0.,0.]),Rotation.identity(),(200.,200.,50.,50.),
                np.full((100,100),2.),np.full((100,100,3),130,dtype=np.uint8),epoch)


def test_no_update_from_unseen_views_and_final_snapshot_equals_batch():
    state=IncrementalSurface(.12)
    frames=[plane(1_000_000_000,.0),plane(2_000_000_000,.2),plane(3_000_000_000,.4)]
    for f in frames[:2]:
        assert state.add(f)==0
        assert not len(state.snapshot()['xyz'])
    assert state.add(frames[2])>0
    world=state.snapshot()
    assert len(world['faces'])>0
    baseline=map_from_views(frames,.12,True,{})
    assert all(np.array_equal(world[k],v) for k,v in baseline.items())
    assert state.lag_statistics()['maximum_s']==2.
    now=frames[2].tick
    for candidate in state.views:
        assert np.max(candidate.first_confirmation)<=now


def test_old_view_or_new_epoch_does_not_mutate_existing_map():
    state=IncrementalSurface(.12)
    state.add(plane(1_000_000_000,0.))
    with pytest.raises(ValueError,match='increasing'):
        state.add(plane(999_999_999,.3))
    with pytest.raises(ValueError,match='epoch'):
        state.add(plane(2_000_000_000,.3,'different'))
    assert len(state.views)==1

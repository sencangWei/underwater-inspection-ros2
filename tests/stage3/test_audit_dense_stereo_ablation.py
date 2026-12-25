from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_dense_stereo_ablation import stages
from reconstruct_stereo_surface import stereo_depth, stereo_matcher


def test_original_products_reproduced_without_changing_matcher():
    rng=np.random.default_rng(12345)
    rgb=rng.integers(0,255,size=(110,480,3),dtype=np.uint8)
    other=np.roll(rgb,-22,axis=1)
    normal, raw_count, checked_count=stereo_depth(rgb,other,90.,stereo_matcher(90.))
    raw,lr,strict=stages(rgb,other,90.,stereo_matcher(90.))
    assert np.array_equal(strict,normal)
    assert (raw>0).sum()==raw_count
    assert (strict>0).sum()==checked_count
    assert np.all(~(strict>0)|(lr>0))
    assert np.all(~(lr>0)|(raw>0))

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from replay_t2_supported_raw_xy import coverage, propagate
from t2_acoustic_inertial_shadow import parse_pair
from t2_causal_xy import NS


STEP = 20_000_000
START = 10*NS
RELEASE = START-STEP
BIAS = np.array([.0003,-.0002,.0001])
ACCEL = np.array([0.,0.,-9.81])


def tape(drop=None):
    for k in range(-155,41):
        if drop is not None and k in drop:
            continue
        tick = START+k*STEP
        if k==25:
            # Availability is earlier, but actual receipt precedes IMU 25 only.
            a,b,c = (START+i*STEP for i in (10,15,20))
            yield parse_pair(f'{a} {b} {c} {a} {b} .1 0')
        yield tick, BIAS, ACCEL


def test_supported_initialisation_with_causal_sonar_and_common_imu_baseline():
    states,bias,warm,updates = propagate(tape(),START,RELEASE,START+40*STEP,lambda *_a,**_kw: None)
    assert warm >= 75 and updates == 1
    assert np.allclose(bias,BIAS)
    assert np.allclose([s.imu_only_position for s in states],0.)
    assert np.allclose([s.position for s in states[:26]],0.)
    assert states[26].position[0] > 0.
    assert not any(s.recent_acoustic for s in states)  # Only one independent packet.


def test_standalone_rejects_gap_and_missing_physical_stationary_prefix():
    for rows,msg in ((tape({10,11,12}),"unbridged"),
                     ([(START,BIAS,ACCEL)],"missing stationary")):
        with pytest.raises(ValueError,match=msg):
            propagate(rows,START,RELEASE,START+40*STEP,lambda *_a,**_kw: None)


def test_coverage_counts_initial_and_final_unsupported_intervals():
    assert coverage([10,30,50],[False,True,False],0,100)==dict(
        fresh_duration_s=20/NS,longest_unsupported_s=50/NS)

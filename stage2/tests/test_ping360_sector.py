"""Native scan boundary and beam coverage regressions for the optional wide sector."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from acoustic_surfels import FastSurfels
from ping360_stream import Inputs, evaluate, fit, old


SECTOR = (-47, 7)
TICK = 50_000_000
ORIGIN = 10_000_000_000


def beam(bin_number, index):
    return dict(bearing_bin=bin_number, stamp_ns=ORIGIN+index*TICK,
                angle_rad=np.deg2rad(bin_number*.9), status='no_supported_near_peak', range_m=None)


@pytest.mark.parametrize("sector", [SECTOR, (-32,16)])
def test_wide_sector_does_not_turn_on_the_original_zero_bound(sector):
    events = []
    inputs = Inputs(lambda event, **fields: events.append((event, fields)), sector=sector)
    lo, hi = sector
    steps = [*range(lo, hi+1), *range(hi-1, lo-1, -1)]
    for n, b in enumerate(steps):
        inputs.add_beam(beam(b,n))
    reports = [row for event,row in events if event == 'traversal']
    assert [(row['direction'], row['beams']) for row in reports] == [('ascending',hi-lo+1),('descending',hi-lo+1)]
    assert {row['status'] for row in reports} == {'native_ready'}
    assert len(inputs.pairs) == 1
    assert inputs.pairs[0][0][0]['end_ns'] == inputs.pairs[0][1][0]['start_ns']


def test_out_of_sector_beam_is_not_a_boundary():
    inputs = Inputs(lambda *a, **k: None, sector=SECTOR)
    with pytest.raises(ValueError, match='unexpected mechanical sector'):
        inputs.add_beam(beam(SECTOR[0]-1,0))


def test_wide_aperture_does_not_admit_only_the_old_minimum_coverage(monkeypatch):
    start, end = ORIGIN, ORIGIN + 60*TICK
    meta = dict(anchor_ns=start)
    row = beam(0,0)
    mock_imu = type('Imu', (), {'header':type('Header', (), {'stamp':start})})()
    monkeypatch.setattr(old, 'tick', lambda stamp: stamp)
    monkeypatch.setattr(fit.common, 'common_beams', lambda *args: ([[row],[row]],list(range(36))))
    verdict = evaluate(((meta,[row]), (meta,[row]), {'support_last_ns':end}, [mock_imu], [], 0),
                       None, None, sector=SECTOR)
    assert verdict['reason'] == 'insufficient_common_native_imu_coverage'


def test_fast_surfels_match_the_frozen_pca_orders():
    rng = np.random.default_rng(711)
    for bins in (np.arange(50), np.r_[np.arange(20), np.arange(25,50)], np.arange(0)):
        line = np.column_stack([.09*bins,.09*np.cos(bins/6)]) + rng.uniform(-.01,.01,(len(bins),2))
        for points in (line, line[::-1], np.stack([line[:,1],line[:,0]],axis=1)):
            original = fit.reg.Surfels(points,bins)
            fast = FastSurfels(points,bins,old.POLICY['surfel'])
            assert np.array_equal(original.points,fast.points)
            assert np.array_equal(original.indices,fast.indices)
            assert np.array_equal(original.normals,fast.normals)


def test_gyro_conditioned_gate_only_replaces_unused_yaw_rank():
    residual = np.zeros(8)
    jac = np.tile(np.eye(2),(4,1))
    pair = (residual,jac,np.ones(8))
    passing = dict(gate_reasons=['degenerate_local_geometry'],normal_svd_ratio_by_direction=[.4,.5])
    fit.apply_imu_rotation_condition(passing, (pair,pair), 1., .008)
    assert passing['gate_reasons'] == [] and passing['conditioned_on_imu_rotation']
    for reasons,normals,bound in (
        (['degenerate_local_geometry','heldout_geometry_rejected'],[.4,.5],.001),
        (['degenerate_local_geometry'],[.01,.5],.001),
        (['degenerate_local_geometry'],[.4,.5],.2),
    ):
        rejected = dict(gate_reasons=reasons.copy(),normal_svd_ratio_by_direction=normals)
        fit.apply_imu_rotation_condition(rejected,(pair,pair),1.,bound)
        assert rejected['gate_reasons']==reasons and 'conditioned_on_imu_rotation' not in rejected


def test_rotation_bound_checks_actual_sim_gyro_covariance_and_exact_knots():
    from sensor_msgs.msg import Imu
    from ping360_stream import integrated_weights, sim_gyro_calibration
    samples=[Imu() for _ in range(150)]
    for index, message in enumerate(samples):
        message.header.stamp.sec, message.header.stamp.nanosec=divmod(ORIGIN+index*20_000_000,1_000_000_000)
        message.angular_velocity_covariance = (np.eye(3)*1e-6).ravel().tolist()
    assert sim_gyro_calibration(samples,ORIGIN)==(0.,1e-6,125)
    samples[42].angular_velocity_covariance[0] = 0.
    assert sim_gyro_calibration(samples,ORIGIN) is None
    np.testing.assert_allclose(integrated_weights(np.array([0.,.020]),.005,.015),[.005,.005])

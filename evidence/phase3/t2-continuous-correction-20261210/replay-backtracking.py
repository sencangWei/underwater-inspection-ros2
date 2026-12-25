import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[3]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import json
from pathlib import Path
import sqlite3
import sys
root = Path.cwd()
sys.path[:0] = [str(root/'stage3'), str(root/'stage2')]
from sensor_msgs.msg import Imu
import ping360_stream as stream
from replay_t2_fixture_inertial import verify_white_gyro_fixture
from score_t2_sector_capture import score_capture
from t2_planar_sonar_map import read_topic, source_ns
from t2_sector_warm_start import backtracking_retry
capture, out = [Path(x).resolve() for x in sys.argv[1:]]
meta = json.loads((capture/'acquisition.json').read_text())
verify_white_gyro_fixture(meta, capture/'config_snapshot/world.scn')
raw, = (capture/'raw').glob('*.db3')
with sqlite3.connect(raw.as_uri()+'?mode=ro',uri=True) as conn:
    imu = read_topic(conn,'/t2_sector_fixture/imu',Imu)
first = source_ns(imu[0].header.stamp)
cutoff = first+stream.PINNED_PREFIX_NS
assert cutoff < meta['first_observed_clock_ns']+round(meta['task_offset_s']*10**9)
cal = stream.sim_gyro_calibration(imu,first)
assert cal is not None
base=stream.evaluate
def evaluate(job,*args,**kwargs):
    if job[2]['available_ns'] >= cutoff:
        kwargs['verified_sim_gyro']=cal
    solve = kwargs.get('velocity_fitter', stream.fit.fit)
    def retry(data,dt,yaw,**options):
        prior = solve(data,dt,yaw,**options)
        return backtracking_retry(stream.fit,prior,data,dt,yaw,**options)
    kwargs['velocity_fitter'] = retry
    return base(job,*args,**kwargs)
stream.evaluate=evaluate
print('Existing pinned-sim gyro uncertainty bound and coherent stress test',cal, 'source cutoff',cutoff,flush=True)
score_capture(capture,out,fixture_speed_envelope=True,causal_warm_start=True,oscillation_retry=True,task_only_support=True)

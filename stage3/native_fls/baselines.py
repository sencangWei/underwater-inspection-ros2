"""Post-run diagnostics on the uncompressed Stonefish archive; no estimator input."""
import sys as _sys
from pathlib import Path as _Path
_ROOT = _Path(__file__).resolve().parents[2]
for _p in (_ROOT / 'tools' / 'score', _ROOT / 'tools' / 'plot'):
    if str(_p) not in _sys.path:
        _sys.path.insert(0, str(_p))
import json
from pathlib import Path
import sqlite3
import sys

import numpy as np
from fls_native_measurement import measure
from live_opti_acoustic_cloud import RAW_FLS, Image
from score_live_fls import messages, Odometry


def evaluate(run):
    db=sqlite3.connect((run/'raw/raw_0.db3').resolve().as_uri()+'?mode=ro',uri=True)
    try:
        t,x=np.array([(ns,m.pose.pose.position.x) for ns,m in messages(db,'/bluerov2/odometry',Odometry)]).T
        stamps,ranges=np.array([(ns,measure(np.frombuffer(m.data,np.uint8).reshape(m.height,m.width)))
                                for ns,m in messages(db,RAW_FLS,Image)],dtype=float).T
    finally:
        db.close()
    assert np.all(np.diff(stamps)>0) and np.all(np.diff(t)>0)
    pos=np.interp(stamps,t,x,left=np.nan,right=np.nan)
    result={}
    for lag in (.3,1,2,3,4,6,8):
        j=np.searchsorted(stamps,stamps+lag*1e9)
        i=np.where(j<len(stamps))[0]
        j=j[i]
        motion=pos[j]-pos[i]
        error=ranges[i]-ranges[j]-motion
        valid=np.isfinite(error)&(stamps[j]-stamps[i]<(lag+.12)*1e9)
        result[lag]=dict(n=int(valid.sum()),median_travel_mm=float(np.median(abs(motion[valid]))*1000),
                         p95_error_mm=float(np.percentile(abs(error[valid]),95)*1000))
    return result


if __name__=='__main__':
    print(json.dumps(evaluate(Path(sys.argv[1])),indent=2))

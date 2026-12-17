"""Reproduce the sealed #25 short segment only. No simulator or actuation."""
from pathlib import Path
import json
import sys
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'entry28'))
from trial import FLAGS,file_sha
import run_b0_native_timing_replay as driver


def replay(prefix,mode):
    if mode not in ('on','off'):
        raise ValueError(mode)
    proof=json.loads((HERE.parent/'entry28/prefix25.json').read_text())
    manifest=json.loads((HERE/'candidate.json').read_text())
    out=HERE/('prefix25'+mode)
    source=HERE.parent/'B0_svin2_rear_pillar_survey_25'
    def check():
        if (file_sha(prefix/proof['db_name'])!=proof['prefix_db_sha256'] or
                file_sha(prefix/'metadata.yaml')!=proof['prefix_metadata_sha256']):
            raise ValueError('changed #25 prefix')
    check()
    extra={'STAGE2_VIO_WEAK_PRIOR_GATE':'1'} if mode=='on' else {}
    with patch.dict(driver.ENV,extra):
        ok=driver.replay(source,out,Path(manifest['candidate']),manifest['candidate_sha256'],219,
                         FLAGS,record_state=True,b0_prefix=prefix,pillar_iteration_probe=8)
    check()
    if not ok:
        raise RuntimeError((out/'summary.json').read_text())
    (out/'verified-input.json').write_text(json.dumps({k:proof[k] for k in
        ('prefix_db_sha256','prefix_metadata_sha256')},indent=2)+'\n')


if __name__=='__main__':
    replay(Path(sys.argv[1]).resolve(),sys.argv[2])

"""Post-run scoring. Verify the two arms differ only in the optional prior gate."""
from pathlib import Path
import json,re,sys
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'entry28'))
from metrics import measure,read

def main():
    proof=read(HERE.parent/'entry28/prefix25.json')
    truth=read(HERE.parent/'entry28/evaluation25-only.json')
    baseline=HERE.parent/'entry30/direct25a'
    ref=read(baseline/'command.json')
    ticks,base=measure(baseline,ref,proof,truth)
    reports={'baseline':base}
    for mode in ('off','on'):
        folder=HERE/('prefix25'+mode)
        reference=read(baseline/'command.json')
        if mode=='on':
            reference['env']['STAGE2_VIO_WEAK_PRIOR_GATE']='1'
        t,info=measure(folder,reference,proof,truth)
        np.testing.assert_array_equal(t,ticks)
        assert info['config']==base['config']
        reports[mode]=info
        records=[dict(re.findall(r'(\w+)=(\d+)',line)) for line in (folder/'native.log').read_text().splitlines()
                 if '[STAGE2_PRIOR_VISUAL_GATE]' in line]
        assert bool(records)==(mode=='on')
        for r in records:
            assert int(r['historical'])==int(r['prior_kept'])+int(r['removed'])
            assert r['failed']=='0' and r['pose_valid']=='1'
        info['gated_frames']=len(records)
        for k in ('historical','prior_kept','removed'):
            info[k]=sum(int(r[k]) for r in records)
    assert reports['off']['state_sha']==base['state_sha']
    assert reports['on']['removed']>0 and reports['on']['prior_kept']>0
    (HERE/'results.json').write_text(json.dumps(reports,indent=2)+'\n')
    for key,v in reports.items():
        print(key,v['entry'],v.get('gated_frames'),v.get('removed'),v['state_sha'][:12])

if __name__=='__main__':
    main()

"""Isolated B0 replay only. Source scripts/env.sh and the FLS bridge setup first."""
import argparse
import json
from pathlib import Path
import sys

from build import ROOT
from audit import audit, axis_errors, delta_errors
sys.path.insert(0, str(ROOT/'stage4'))
import review_replay
from paired_score import score


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('capture',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('arm',choices=['on','off','score'])
    parser.add_argument('--domain',type=int,default=219)
    parser.add_argument('--sequence',type=int,default=145)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--plane',action='store_true')
    modes.add_argument('--orbit',action='store_true')
    weights=parser.add_mutually_exclusive_group()
    weights.add_argument('--adaptive',action='store_true')
    weights.add_argument('--fixed-um',type=int,help='fixed orbit range sigma in micrometres (4000..24000)')
    parser.add_argument('--rate',type=float,default=1.)
    args=parser.parse_args()
    if args.fixed_um is not None and not 4000<=args.fixed_um<=24000:
        parser.error('--fixed-um must be between 4000 and 24000')
    if (args.adaptive or args.fixed_um is not None) and not args.orbit:
        parser.error('weight options require --orbit')
    run=args.capture/f'B0_svin2_rear_pillar_survey_{args.sequence}'
    bag=args.capture/f'paired{args.sequence}'
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=True)
    if args.orbit and not (run/'config_snapshot/pier-sweep').is_file():
        parser.error('orbit requires a sealed two-level main pier capture')
    if args.arm=='score' and args.orbit:
        from orbit_score import evaluate
        result=evaluate(run,out)
        for arm in ('off','on'):
            print(arm,result[arm]['full']['horizontal'],result[arm]['lower']['horizontal'])
        return
    if args.arm=='score':
        for arm in ('on','off'):
            summary=json.loads((out/arm/'summary.json').read_text())
            if not summary['completed'] or any(summary['process_exit'].values()):
                raise RuntimeError(f'{arm} did not exit cleanly: {summary}')
        commands=[json.loads((out/arm/'command.json').read_text()) for arm in ('off','on')]
        assert commands[0]['candidate_sha256']==commands[1]['candidate_sha256']
        assert all(not x['truth_or_actuation_replayed'] for x in commands)
        assert [c['env']['B0_FLS_FRONT'] for c in commands]==['0','1']
        plane=commands[1]['env'].get('B0_FLS_PLANE')=='1'
        assert plane==args.plane
        result=score(run,out/'off',out/'on')
        finish=next(r for r in map(json.loads,(run/'pilot.jsonl').read_text().splitlines())
                 if r['event']=='task_finished')
        end=finish['source_ns']
        duration=end-result['task_start_ns']
        result['task_duration_s']=duration*1e-9
        result['capture_paused_s']=finish.get('paused_ns',0)*1e-9
        result['capture_tracking_losses']=finish.get('loss_count',0)
        result['mode']='startup_plane' if plane else 'active_keyframe'
        result['acoustic']=audit(out/'on/native.log',bag,result['task_start_ns'],end,plane)
        print(result['acoustic'])
        result["delta_check"]=delta_errors(run,out/"on/native.log",result["task_start_ns"],end)
        result['capture_sequence']=args.sequence
        counts={result[k]['task_count'] for k in ('online','original','review')}
        # Require identical actual timestamps, report capture gaps separately.
        result['nominal_frames_at_10hz']=round(duration/1e8)
        frames=[d['source_ns'] for d in map(json.loads,(out/'off/native-state.jsonl').read_text().splitlines())
                if result['task_start_ns']<=d['source_ns']<end]
        result['max_output_interval_ms']=max(b-a for a,b in zip(frames,frames[1:]))/1e6
        if counts!={result['common_task']}:
            raise ValueError(f'incomplete full-task comparison: {counts}, common {result["common_task"]}')
        for name,arm in [('original','off'),('review','on')]:
            result[arm]=result.pop(name)
            axes=axis_errors(run,out/arm,result["anchor_ns"],result["task_start_ns"],end)
            assert abs(axes.pop("horizontal")["p95_cm"]-result[arm]["xy"]["p95_cm"])<1e-7
            result[arm].update(axes)
            count=(out/arm/'native.log').read_text(errors='replace').count('[B0_FLS_FACTOR]')
            assert (count>0)==(arm=='on')
            result[arm]['factors']=count
            print(arm,count,result[arm]['xy'])
        # The inherited fixed windows stop at 72.1 s and exclude long pauses.
        for name in ('online','off','on'):
            result[name].pop('windows',None)
        for old in ['original_vs_review','online_vs_review']:
            result[old.replace('original','off').replace('review','on')]=result.pop(old)
        (out/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
        return
    review_replay.HERE=ROOT/'.local/b0-fls-front'
    review_replay.driver.ENV['B0_FLS_FRONT']=str(int(args.arm=='on'))
    review_replay.driver.ENV['B0_FLS_PLANE']=str(int(args.plane))
    review_replay.driver.ENV['B0_FLS_ORBIT']=str(int(args.orbit))
    review_replay.driver.ENV['B0_FLS_ADAPTIVE']=str(int(args.adaptive))
    review_replay.driver.ENV['B0_FLS_FIXED_UM']=str(args.fixed_um or 12000)
    review_replay.replay(run,bag,'highlight',args.domain,out/args.arm,
                         playback_rate=args.rate,max_duration_s=560 if args.orbit else 300)


if __name__=='__main__':
    main()

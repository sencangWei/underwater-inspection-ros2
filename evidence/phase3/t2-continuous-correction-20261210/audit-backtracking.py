"""Score the retry against the already frozen 11-factor baseline."""

import json

from audit import HERE, NS, load, stats, support


FROZEN = HERE.parent/'t2-fixture-speed-profile-20261210'


def fitted(folder):
    doc = json.loads((folder/'summary.json').read_text())
    rows = [r for line in (folder/'staged-registrations.jsonl').read_text().splitlines()
            if (r := json.loads(line)).get('status') == 'accepted']
    errors = doc['sectors']['staged']['registration_error_m']
    assert len(rows) == len(errors)
    return {r['decision_clock_ns']: dict(task_s=(r['decision_clock_ns']-doc['task_start_ns'])/NS,
                                        body_displacement_error_offline_m=error,
                                        velocity_rank_ratio=r['velocity_rank_ratio_by_direction'],
                                        heldout_inliers=r['heldout_inliers_each_direction'],
                                        heldout_plane_rms_m=r['heldout_plane_rms_m'])
            for r,error in zip(rows,errors)}


def evaluate(out):
    states, summary = load(out)
    events = [json.loads(line) for line in (out/'acoustic_events.jsonl').read_text().splitlines()]
    by_arrival = {r['source_ns']:r['moving_ns'] for r in events if r['event']=='accepted'}
    return states, dict(support=support(states,by_arrival),seam=stats(states,summary,by_arrival))


def compare(n):
    old, new = fitted(FROZEN/f'cloud-{n}-048-bounded-yaw'), fitted(HERE/f't2-{n}-backtracking')
    added, displaced = new.keys()-old.keys(),old.keys()-new.keys()
    old_states, before = evaluate(HERE/f't2-{n}-11')
    new_states, after = evaluate(HERE/f't2-{n}-backtracking-inertial')
    if added or displaced:
        cutoff=min(added|displaced)
        assert [r for r in old_states if r[0]<cutoff]==[r for r in new_states if r[0]<cutoff]
    else:
        assert new_states==old_states
    return dict(baseline=before,backtracking=after,
                added=[new[k] for k in sorted(added)],displaced=[old[k] for k in sorted(displaced)])


if __name__=='__main__':
    print(json.dumps({n:compare(n) for n in ('01','04')},indent=2,allow_nan=False))

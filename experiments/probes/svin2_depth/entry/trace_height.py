"""Trace logged RTAB-Map Z corrections and check accepted graph links against recorded input poses."""
import json
import sqlite3
import struct
import sys
from collections import Counter, defaultdict
from pathlib import Path


def stats(seq):
    a = sorted(abs(v) for v in seq)
    return dict(n=len(a), p95=a[int(.95*(len(a)-1))], peak=a[-1],
                over1=sum(v>1 for v in a))


def trace(run, out):
    assert (run/'summary.json').is_file() and not list(run.glob('rtabmap.db-*'))
    t0 = next(x['source_ns'] for x in map(json.loads,(run/'pilot.jsonl').read_text().splitlines())
              if x['event']=='task_started')
    tr = []
    for line in (run/'unified_map_tf.jsonl').read_text().splitlines():
        row = json.loads(line)
        t = (row['stamp_ns']-t0)*1e-9
        if 0 <= t < 1440:
            tr.append((t, row['z_m'], row['source']))
    j = dict(z_m=stats(z for _,z,_ in tr), peak=max(tr,key=lambda a:abs(a[1])),
             above_metre=Counter(k for _,z,k in tr if abs(z)>1))
    jumps = [(b[0], a[1], b[1], b[2]) for a,b in zip(tr,tr[1:]) if abs(a[1]-b[1])>1]
    j['jumps'] = jumps
    db = sqlite3.connect((run/'rtabmap.db').as_uri()+'?mode=ro&immutable=1',uri=True)
    nodes = {i:(t-t0/1e9,struct.unpack('<12f',p),m) for i,t,p,m in
             db.execute('select id,stamp,pose,map_id from Node')}
    links = defaultdict(list)
    for i,k,typ,h,info in db.execute('select from_id,to_id,type,transform,information_matrix from Link where from_id>to_id'):
        t, a, m = nodes[i]
        u, b, n = nodes[k]
        if n != m:
            continue
        # Compare both endpoints along the world Z axis. Pose and link are 3 x 4 row-major.
        r = struct.unpack('<12f',h)
        measured = sum(x*y for x,y in zip(a[8:11], r[3::4]))
        dz = b[11]-a[11]
        information = struct.unpack('<36d',info)[14]
        links[typ].append((i,k,t,u,measured-dz,measured,dz,information))
    db.close()
    j['groups'] = {k:{'disagreement_m':stats(v[4] for v in rows),
                      'top':sorted(rows,key=lambda a:-abs(a[4]))[:5]} for k,rows in links.items()}
    assert j['groups'][0]['disagreement_m']['p95']<.01
    j['map_ids'] = sorted({a[2] for a in nodes.values()})
    out.write_text(json.dumps(j,indent=2)+'\n')
    print(out.name,j['z_m'],j['peak'],len(jumps),j['above_metre'])
    for typ,g in sorted(j['groups'].items()):
        s = g['disagreement_m']
        print(typ, s['n'],round(s['p95'],4),round(s['peak'],4),s['over1'],*[round(x,3)for x in g['top'][0]])


if __name__ == '__main__':
    trace(Path(sys.argv[1]),Path(sys.argv[2]))

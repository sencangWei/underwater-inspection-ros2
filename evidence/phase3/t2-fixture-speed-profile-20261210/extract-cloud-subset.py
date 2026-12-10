from hashlib import sha256
import json
from pathlib import Path
import shutil
import sqlite3
import struct
import sys
import tarfile
import tempfile

source = Path('/root/autodl-tmp/stage4/evidence-stage3/T2_native720_followup')
wanted = {'/clock'} | {'/t2_sector_fixture/'+n for n in ('odometry','imu','pressure','staged/last_beam')}
with tempfile.TemporaryDirectory(prefix='t2-speed-subset-') as tmp:
    root=Path(tmp)
    for number in ('01','04'):
        origin=source/f'T2_programmed_sector_720p_4090d_{number}'
        capture=root/f'cloud-{number}'
        (capture/'raw').mkdir(parents=True)
        (capture/'config_snapshot').mkdir()
        for path in ('acquisition.json','config_snapshot/world.scn','config_snapshot/robot.scn','capture-audit.json'):
            shutil.copyfile(origin/path, capture/path)
        source_db, = (origin/'raw').glob('*.db3')
        dest=capture/'raw/subset.db3'
        with sqlite3.connect(source_db.as_uri()+'?mode=ro',uri=True) as inp, sqlite3.connect(dest) as out:
            for table in ('topics','messages'):
                out.execute(inp.execute("SELECT sql FROM sqlite_master WHERE type='table' AND name=?",(table,)).fetchone()[0])
            columns=[r[1] for r in inp.execute('PRAGMA table_info(topics)')]
            name_at=columns.index('name')
            topics=[r for r in inp.execute('SELECT * FROM topics') if r[name_at] in wanted]
            assert {r[name_at] for r in topics}==wanted
            ids={r[0]:r[name_at] for r in topics}
            out.executemany(f"INSERT INTO topics VALUES ({','.join(['?']*len(columns))})",topics)
            sums={t:(sha256(),0) for t in ids}
            query=f"SELECT id,topic_id,timestamp,data FROM messages WHERE topic_id IN ({','.join(['?']*len(ids))}) ORDER BY id"
            def exact_rows(connection, record=False):
                for message_id,tid,timestamp,data in connection.execute(query,tuple(ids)):
                    digest,count=sums[tid]
                    if record:
                        digest.update(struct.pack('>qqqQ',message_id,tid,timestamp,len(data)))
                        digest.update(data)
                        sums[tid]=(digest,count+1)
                    yield message_id,tid,timestamp,data
            out.executemany('INSERT INTO messages(id,topic_id,timestamp,data) VALUES (?,?,?,?)',exact_rows(inp,True))
            out.execute('CREATE INDEX timestamp_idx ON messages(timestamp ASC)')
        with sqlite3.connect(dest.as_uri()+'?mode=ro',uri=True) as check:
            comparison={}
            for message_id,tid,timestamp,data in exact_rows(check):
                digest,count=comparison.get(tid,(sha256(),0))
                digest.update(struct.pack('>qqqQ',message_id,tid,timestamp,len(data)))
                digest.update(data)
                comparison[tid]=(digest,count+1)
            assert {t:(h.hexdigest(),n) for t,(h,n) in sums.items()}=={t:(h.hexdigest(),n) for t,(h,n) in comparison.items()}
        (capture/'subset-manifest.json').write_text(json.dumps({
            'source_bag':str(source_db.resolve()), 'source_bag_size':source_db.stat().st_size,
            'subset_bag_sha256':sha256(dest.read_bytes()).hexdigest(),
            'topic_exact_serialized_message_audit':{ids[t]:{'count':n,'sha256':h.hexdigest()} for t,(h,n) in sums.items()},
            'hash_order':'sqlite message id ascending, big endian signed 64-bit id/topic_id/receive timestamp, unsigned 64-bit data length, original serialized CDR bytes'},
            indent=2)+'\n')
    with tarfile.open(fileobj=sys.stdout.buffer,mode='w|') as tar:
        for f in root.iterdir():
            tar.add(f,arcname=f.name)

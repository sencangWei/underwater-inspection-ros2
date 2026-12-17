import json,sys,pathlib,statistics
for folder in sys.argv[1:]:
 p=pathlib.Path(folder)
 rows=list(map(json.loads,(p/'pilot.jsonl').read_text().splitlines()))
 t=next(e['source_ns'] for e in rows if e['event']=='task_started')
 end=next((e['source_ns'] for e in rows if e['event']=='task_finished'),rows[-1]['source_ns'])
 lag=[(e['source_ns']-e['stamp_ns'])/1e6 for e in rows if e['event']=='odom_receipt' and t<=e['source_ns']<end]
 print(p.name,len(lag),statistics.median(lag),statistics.quantiles(lag,n=100)[94],sum(e['event']=='tracking_loss' for e in rows))

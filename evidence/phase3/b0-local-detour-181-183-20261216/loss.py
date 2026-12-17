import json,pathlib,sys,collections,bisect
for path in sys.argv[1:]:
 p=pathlib.Path(path)
 losses=[e['source_ns'] for e in map(json.loads,(p/'pilot.jsonl').read_text().splitlines()) if e['event']=='tracking_loss']
 snaps=[(e['output_ns'],e['reason']) for e in map(json.loads,(p/'feedback.jsonl').read_text().splitlines()) if e['event']=='snapshot' and e.get('output_ns')]
 snaps.sort()
 print(p.name,len(losses))
 for lookback in (0,50,100):
  reasons=[]
  for t in losses:
   i=bisect.bisect_right(snaps,(t,'zzz'))
   reasons.append(next((r for stamp,r in reversed(snaps[max(0,i-80):i]) if t-stamp<=lookback*1000000 and r!='selected_source_admitted'),'unmatched'))
  print(lookback,collections.Counter(reasons))

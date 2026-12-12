from pathlib import Path
import csv,json
root=Path(__file__).parent
before=list(csv.DictReader((root/'before.csv').open()))
after=list(csv.DictReader((root/'after.csv').open()))
assert len(before)==len(after)
assert all(a['index']==b['index'] and a['sensor_us']==b['sensor_us'] for a,b in zip(before,after))
result=dict(frames=len(after),before_valid=sum(r['valid']=='1' for r in before),after_valid=sum(r['valid']=='1' for r in after),inferred_frames=sum(r['estimated']=='1' for r in after),gained_frames=sum(a['valid']=='0' and b['valid']=='1' for a,b in zip(before,after)),lost_frames=sum(a['valid']=='1' and b['valid']=='0' for a,b in zip(before,after)))
print(json.dumps(result,indent=2))
print('These are detector-output counts, not ground-truth accuracy.')

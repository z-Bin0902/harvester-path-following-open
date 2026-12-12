"""Read-only verifier. Standard library only."""
import csv
from run import Path,HERE,sha,inputs,sys,json
project=Path(sys.argv[1]).expanduser().resolve() if len(sys.argv)>1 else HERE.parents[1]
tasks=inputs(project)
for f,s in json.loads((HERE/'results_sha256.json').read_text()).items():
    if sha(HERE/f)!=s:raise RuntimeError(f)
with (HERE/'summary/evidence.csv').open(encoding='utf-8-sig') as f:items=list(csv.DictReader(f))
def key(q):return q['cohort'],str(q['route']),str(q['seed']),q['mode']
if len(items)!=192 or len(set(map(key,items)))!=192:raise RuntimeError('Number of runs')
if set(map(key,tasks))!={key(q) for q in items if q['from_study']=='fourway'}:raise RuntimeError('Schedule mismatch')
for q in items:
    root=HERE if q['from_study']=='fourway' else project/'experiments/normal_measurement_v2'
    for path,digest in [('trajectory','mat_sha256'),('outcome','json_sha256')]:
        if sha(root/q[path])!=q[digest]:raise RuntimeError(str(root/q[path]))
print('PASS: 120 supplemental + 72 reused traces and 192 outcome files, inputs and report checked.')

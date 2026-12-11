"""Content-only source snapshots and final hash seal; no numerical work."""
from pathlib import Path
import hashlib
import json
import re
from datetime import datetime, timezone

root=Path(__file__).resolve().parents[2]
test=Path(__file__).resolve().parent
out=root/'results/mhe_arrival_relinearization_20261022'
assert not (out/'seal_manifest.json').exists(), 'Preserve an existing seal.'
assessment=json.loads((out/'assessment.json').read_text())
assert assessment['optimization_calls']==1200 and assessment['stop_gate_applied']
assert json.loads((out/'audit.json').read_text())['passed']
assert (out/'numerical_work_closed.json').exists()

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

checks={}
for label in ('protected_before.json','old_evidence_before.json','frozen_source.json'):
    entries=json.loads((out/label).read_text())
    changed=[a['path'] for a in entries if digest(root.parent/a['path'])!=a['sha256']]
    assert not changed,(label,changed)
    checks[label]={'files':len(entries),'changed':changed}
for target in re.findall(r'\]\(([^)]+)\)',(out/'REPORT.md').read_text()):
    if '://' not in target:assert (out/target).resolve().is_file(),target

sources=out/'analysis_source';sources.mkdir()
for p in sorted(test.glob('*')):
    if p.is_file(): (sources/p.name).write_bytes(p.read_bytes())
p=root/'tests/mhe_parameter_residual_ablation/read_mat_v5.py'
(sources/p.name).write_bytes(p.read_bytes())
(out/'CURRENT_STATUS_after.md').write_bytes((root/'docs/CURRENT_STATUS.md').read_bytes())
final={'passed':True,'manifest_checks':checks,'report_links_exist':True,
    'status_snapshot_sha256':digest(out/'CURRENT_STATUS_after.md'),
    'source_snapshot_count':len(list(sources.iterdir())),
    'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0}
(out/'final_integrity.json').write_text(json.dumps(final,ensure_ascii=False,indent=2)+'\n')
entries=[]
for p in sorted(out.rglob('*')):
    if p.is_file() and p.name not in ('seal_manifest.json','seal_summary.json'):
        entries.append({'path':str(p.relative_to(out)),'bytes':p.stat().st_size,'sha256':digest(p)})
stamp=datetime.now(timezone.utc).isoformat()
manifest={'sealed_utc':stamp,'scope':'All failed-startup evidence, authorized recovery, 1200 unique calls, complete comparisons, source snapshots, read-only audits and final report. Content-hash seal; excludes seal_manifest.json and seal_summary.json.',
    'file_count':len(entries),'total_bytes':sum(x['bytes'] for x in entries),'files':entries}
(out/'seal_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
assert all(digest(out/x['path'])==x['sha256'] for x in entries)
summary={'status':'SEALED/MATCH','sealed_utc':stamp,'file_count':manifest['file_count'],'total_bytes':manifest['total_bytes'],
    'manifest_sha256':digest(out/'seal_manifest.json'),'performance_passed':False,'conclusion_allowed':False,
    'optimization_calls':1200,'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0}
(out/'seal_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(summary,ensure_ascii=False,indent=2))

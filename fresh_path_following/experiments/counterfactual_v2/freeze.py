"""Write a digest manifest once. Future runs verify it before accepting a protocol."""
import hashlib,json,sys
from pathlib import Path
study=Path(__file__).resolve().parent
project=Path(sys.argv[1]).resolve()
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
sources=[study/n for n in ['cf_rollout.cpp','make_experiment.py','schedule.json','counterfactual_trial.m','protocol.md','setup_cf.m','run_slice.m']]+sorted((study/'+counterfactual_v2').glob('*.m'))
parent=[project/n for n in ['tests/adaptive_shared/protocol.json','tests/adaptive_shared/shared_trial.m','tests/adaptive_shared/shared_road.m','tests/adaptive_shared/summarize_shared.py','src/+adaptive_shared/LowPriorBaseline.m','src/+adaptive_shared/ShadowValueRL.m','tests/dualtrack_value/ValueTrack.m','results/adaptive_shared_v1/implementation_sha256.json']]
data={str(p.relative_to(study)):digest(p) for p in sources}
data.update({'v1/'+str(p.relative_to(project)):digest(p) for p in parent})
out=study/'registered_sha256.json'
if out.exists():
    if json.loads(out.read_text())!=data:raise SystemExit('Frozen study source mismatch.')
else:
    out.write_text(json.dumps(data,sort_keys=True,indent=2)+'\n')
print(len(data),'registered source, protocol and parent hashes')

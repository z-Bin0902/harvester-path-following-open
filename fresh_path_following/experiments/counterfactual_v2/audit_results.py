"""Index every native recording and extract same-route differences and exposure."""
import csv, hashlib, json, sys
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.io import loadmat

study=Path(__file__).resolve().parent;summary=study/'summary'
project=Path(sys.argv[1]).resolve()
protocol=json.loads((study/'schedule.json').read_text())
with (summary/'cases.csv').open(encoding='utf-8-sig') as file:cases=list(csv.DictReader(file))
def save(name,rows):
    with (summary/name).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def get(folder):
    o=loadmat(folder/'trajectory.mat',simplify_cells=True)
    return dict(zip(o['names'],o['trace'].T)),o
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1<<20),b''):h.update(block)
    return h.hexdigest()
manifest=[];pairs=[];zero=[];one=[];same=[]
for j in protocol:
    name=Path('runs')/j['family']/j['scene']/str(j['seed'])/j['mode'];folder=study/name
    d=json.loads((folder/'outcome.json').read_text())
    assert (j['scene'],j['seed'],j['mode'])==(d['scene'],d['seed'],d['mode'])
    k={i:j[i] for i in ('family','scene','seed','mode')}
    manifest.append(dict(**k,stage=j['stage'],stop=d['stop'],ticks=d['ticks'],trace=str(name/'trajectory.mat'),
                         sha256=digest(folder/'trajectory.mat'),outcome=str(name/'outcome.json'),outcome_sha256=digest(folder/'outcome.json')))
    if j['family']=='zeroStraight':
        z,raw=get(folder);a=dict(zip(raw['auditNames'],raw['audit'].T))
        entry=np.flatnonzero(z['station']>=raw['gates'][0])[0]
        first_u=np.flatnonzero(abs(z['command'])>=np.deg2rad(1));first_act=np.flatnonzero(abs(z['actual'])>=np.deg2rad(1))
        zero.append(dict(**k,entry_s=z['t'][entry],command_lead_1deg_s=z['t'][entry]-z['t'][first_u[0]],
                         measured_lead_1deg_s=z['t'][entry]-z['t'][first_act[0]],
                         initial_pulse_sign=int(np.sign(np.sum(a['probeRequested'][10:20]))),
                         probe_peak_deg=np.rad2deg(max(abs(a['probeDelivered']))),
                         model_updates_at_entry=z['modelUpdates'][entry],value_updates_at_entry=z['valueUpdates'][entry]))
    if j['mode']=='micro' and j['family']=='E4':
        z,raw=get(folder);other,_=get(folder.parent/'forecast')
        a=dict(zip(raw['auditNames'],raw['audit'].T))
        identical=all(np.array_equal(z[n],other[n]) for n in ['x','y','ey','command','alpha','actual'])
        same.append(identical)
        if np.any(a['probeIndex']):one.append({'scene':j['scene'],'seed':j['seed'],'start_s':float(z['t'][a['probeIndex']>0][0]),
                                                'nonzero_ticks':int(sum(np.abs(a['probeDelivered'])>1e-12))})
    if j['stage']==3 or (j['stage']==2 and j['mode']!='micro'):continue
    comparator='half' if j['stage']==1 else 'forecast'
    candidates=[c for c in cases if (c['family'],c['scene'],int(c['seed']))==(j['family'],j['scene'],j['seed'])]
    new=next(c for c in candidates if c['mode']==j['mode']);base=next(c for c in candidates if c['mode']==comparator)
    rec=dict(**k,baseline=comparator)
    for x in ['complete','retained','planned_exits','arc_RMS_cm','first_arc_cm','second_arc_cm','whole_RMS_cm','first_peak_cm']:
        rec['base_'+x]=base[x];rec['new_'+x]=new[x];rec['change_'+x]=float(new[x])-float(base[x])
    pairs.append(rec)
save('evidence_index.csv',manifest);save('paired_cases.csv',pairs);save('zero_entry.csv',zero)
native=[c for c in cases if c['mode'] in ('forecast','micro')]
assert Counter(m['stage'] for m in manifest)=={1:14,2:48,3:12}
total=lambda col:sum(int(c[col]) for c in native)
audit=dict(new_arms_complete=total('complete'),new_arm_trips=len(native),legacy_replays=12,ticks=total('ticks'),
    scored_ticks=total('scored_ticks'),deadline_misses=total('deadline_misses'),fallbacks=total('fallbacks'),
    echo_error=max(float(c['echo_error']) for c in native),max_command_reconstruction_error=max(float(c['max_mix_probe_error']) for c in native),
    amp_violations=total('amplitude_violations'),slew_violations=total('slew_violations'),alpha_slew_violations=total('alpha_slew_violations'),
    mhe_invalid=total('mhe_invalid'),rl_invalid=total('rl_invalid'),physically_identical_track_pairs=int(sum(same)),track_probe_exposure=one)
assert audit['new_arm_trips']==62 and len(same)==12
(summary/'audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2)+'\n')
print(audit)

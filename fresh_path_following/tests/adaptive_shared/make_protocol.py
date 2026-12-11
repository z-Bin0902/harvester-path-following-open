"""Freeze test routes, physical conditions, denominators and paired policies before opening outcomes."""
from pathlib import Path
import json
root=Path(__file__).resolve().parents[2]
prior=root/'results'
if not (prior/'continual_omega_20261208/protocol.json').exists():
    prior=root.parent/'legacy_archive/fresh_path_following/results'
def read(p):return json.loads((prior/p).read_text())
items=[]
def job(family,case,seed,arm):
    items.append(dict(family=family,scene=case['id'],case=case,seed=seed,arm=arm))
for path in ['continual_omega_20261208/protocol.json','continual_omega_20261208/replication/protocol.json']:
    m=read(path)
    for c in m['holdout']:
        case={**c,'path':'compound_omega','load_fraction':m['load_fraction'],'side_fraction':m['side_fraction'],'offset_deg':0}
        for seed in m['seeds']:
            for arm in ['probe','one','dynamic']:job('E1',case,seed,arm)
m=read('fusion_continuous_20261202/protocol.json'); matrix=['fixed','zero','one','half','three','schedule','dynamic']
for c in m['scenes']:
    case={**c,'loads':[0,0],'load_fraction':[0,1],'side_fraction':[0,1],'side_values':[0,0],'offset_deg':0}
    for arm in matrix:job('GJ',case,c['seed'],arm)
m=read('joint_mismatch_online_20261207/protocol.json')
for c in m['scenes']:
    if not c['id'].endswith('_gap'):continue
    case={**c,'tire':.70,'wn':1.58,'offset_deg':1.5,'loads':[400,1000,1650,2300],'load_fraction':[0,1/3,2/3,1],'load_ramp_s':12,'side_cycle_s':20,
          'side_fraction':m['side_fraction'],'side_values':[1000*x for x in m['side_shape']],'force_n':3000}
    for arm in matrix:job('large',case,c['seed'],arm)
m=read('dualtrack_value_20261208/protocol.json')
for r in m['new_roads']:
    for kind in ['adverse','shock']:
        for seed in m['new_seeds']:
            for arm in ['model','critic','zero','dynamic']:
                job('E4',dict(id=f'r{r}_{kind}',road=r,kind=kind),seed,arm)
out=dict(sample_s=.2,forecast_steps=28,value_steps=12,discount=.985,warm_steps=20,full_steps=60,
    sigma_half=.0002,ema_rate=.25,advantage_slope=5,surprise_weight=3,residual_floor=.025,surprise_ratio=3,gain_slew=.15,preview_steps=10,kappa_low=.012,kappa_high=.08,
    shock=dict(step_time_s=40,unload_time_s=95,mass_before_kg=200,mass_after_kg=2100,paired_counterfactual_window_s=6),
    definitions=dict(cold_instability="Absolute physical header error >2 m or heading error >90 degrees for 1 s, or invalid plant, at t<=6 s. Also report peak and RMS.",
       return_band="After a complete turn the final contiguous suffix in the 6 s window must stay within 0.05 m for at least 1 s. Missing exits count as failures.",
       timing="Measured online method elapsed time per full step. Record startup, p95, max, deadline misses, load and CPU contention. Plant/external evaluation excluded.",
       phase="Full turn and middle constant arc are separate intervals. Curves with a single circular segment are identified separately from Omega turns.",
       independent="probe/model/critic retain the archived ValueTrack cold probe; one uses the new passive-only stack. Each arm sees the same per-route input and starts from scratch.",
       nominal="The controller assumes its fixed empty-chassis nominal snapshot independently of the hidden vehicle. Target speed 2.0 m/s."),
    jobs=items)
file=Path(__file__).with_name('protocol.json')
with file.open('w') as f:json.dump(out,f,ensure_ascii=False,indent=1);f.write('\n')
print(len(items), {v:sum(j['family']==v for j in items) for v in ('E1','GJ','large','E4')})

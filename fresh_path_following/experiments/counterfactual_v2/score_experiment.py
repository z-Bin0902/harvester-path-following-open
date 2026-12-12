"""Score plant truth, causal forks and prediction/actuator audit; never load a controller."""
import csv, json, sys
from collections import defaultdict
from pathlib import Path
import numpy as np
from scipy.io import loadmat

study=Path(__file__).resolve().parent
project=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(project/'tests/adaptive_shared'))
import summarize_shared as scoring

baseline=project/'results/adaptive_shared_v1/runs'
out=study/'summary';out.mkdir(exist_ok=True)
plan=json.loads((study/'schedule.json').read_text());stage_limit=int(sys.argv[2]) if len(sys.argv)>2 else 3
keys=('family','scene','seed','mode')
def csvfile(name,rows):
    if not rows:return
    fields=list(dict.fromkeys(k for row in rows for k in row))
    with (out/(name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def dump(name,d):
    (out/(name+'.json')).write_text(json.dumps(scoring.clean(d),indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def key(j,mode):return dict(family=j['family'],scene=j['scene'],seed=j['seed'],mode=mode)
def metrics(x):
    x=np.asarray(x);return float(np.sqrt(np.mean(x*x))) if len(x) else float('nan')

cases=[];turns=[];load_forks=[];incidents=[];withdrawals=[];timings=defaultdict(list);checked=set()
def read_trial(job,mode,folder,is_new):
    k=key(job,mode)
    instance=tuple(k.values())
    if instance in checked:return
    checked.add(instance)
    if not (folder/'outcome.json').is_file():raise SystemExit(f'Missing {instance}')
    s,t,lf,faults,time=scoring.score(job,folder)
    # Preserve inherited arm in its own column, and carry the actual treatment mode.
    case={**s,**k}
    for turn in t:turns.append({**turn,**k})
    for f in lf:load_forks.append({**f,**k})
    for f in faults:incidents.append({**f,**k})
    timings[job['family'],mode].append(time[0])
    d=loadmat(folder/'trajectory.mat',simplify_cells=True)
    z=dict(zip(d['names'],np.asarray(d['trace']).T));st=z['station'];g=np.asarray(d['gates']).reshape(-1,4)
    for i in np.flatnonzero(z['totalMs']>200):
        incidents.append(dict(**k,type='control_time_over_200ms',t_s=z['t'][i],station_m=st[i],
                              control_ms=z['totalMs'][i],command=z['command'][i],previous=z['uPrev'][i]))
    assert np.all(np.diff(z['modelUpdates'][np.isfinite(z['modelUpdates'])])>=0)
    assert np.all(np.diff(z['valueUpdates'][np.isfinite(z['valueUpdates'])])>=0)
    case['folder']=str(folder.relative_to(study)) if is_new else '../../results/adaptive_shared_v1/runs/'+str(folder.relative_to(baseline))
    complete_first=t[0];case['first_success']=int(complete_first['complete_turn'] and complete_first['arc_RMS_cm']<=11.5 and complete_first['retained'])
    case['first_arc_cm']=t[0]['arc_RMS_cm'];case['second_arc_cm']=t[1]['arc_RMS_cm'] if len(t)>1 else np.nan
    case['first_turn_reached_exit']=int(t[0]['complete_turn']);case['first_exit_retained']=t[0]['retained']
    case['first_peak_cm']=t[0]['turn_peak_cm']
    if is_new and mode!='legacyReplay':
        au=dict(zip(d['auditNames'],np.asarray(d['audit']).T))
        score=au['scored']>.5
        jout=np.column_stack([au[f'J_{i}'] for i in range(9)])
        jm=np.column_stack([au[f'JM_{i}'] for i in range(9)])
        jr=np.column_stack([au[f'JR_{i}'] for i in range(9)])
        firsts=np.column_stack([au[f'firstCmd_{i}'] for i in range(9)])
        weight=au['physicalWeight'][:,None]
        np.testing.assert_allclose(jout[score],(weight*jm+(1-weight)*jr)[score],atol=1e-11)
        selected=np.rint(8*au['alphaTarget'][score]).astype(int)
        np.testing.assert_allclose(jout[score][np.arange(sum(score)),selected],jout[score].min(axis=1),atol=1e-10,rtol=1e-10)
        np.testing.assert_allclose(z['command'][score],firsts[score][np.arange(sum(score)),selected],atol=1e-11)
        mix=(1-z['alpha'])*z['uBase']+z['alpha']*z['uRL']
        np.testing.assert_allclose(z['command'],mix+au['probeDelivered'],atol=1e-11)
        np.testing.assert_allclose(au['mixed'],mix,atol=1e-11)
        assert np.max(z['echoError'])<1e-11
        assert np.all((weight>=0)&(weight<=1))
        if mode=='forecast':assert not np.any(au['probeIndex'])
        # Stock mix_error includes the deliberately added pulse. Preserve it and
        # additionally compute the audited error of the actual augmented command.
        case['max_mix_probe_error']=float(np.max(np.abs(z['command']-mix-au['probeDelivered'])))
        case['scored_ticks']=int(sum(score));case['probe_bursts']=int(sum(au['probeIndex']==1))
        case['probe_ticks']=int(sum(au['probeIndex']>0));case['probe_delivered_ticks']=int(sum(abs(au['probeDelivered'])>1e-12))
        case['probe_max_native']=float(max(abs(au['probeDelivered'])))
        enter=np.flatnonzero(st>=g[0,0])
        before=st<g[0,0];case['straight_peak_cm']=float(max(abs(100*z['ey'][before]),default=0))
        case['burst_before_first']=int(sum((au['probeIndex']==1)&before))
        if enter.size:
            j=enter[0];case['first_turn_entry_s']=z['t'][j];case['model_updates_first_entry']=z['modelUpdates'][j]
            case['action_energy_pre_entry_max']=float(np.max(au['actionEnergy'][:j+1]))
            case['act_span_pre_entry_max']=float(np.max(au['sensorActSpan'][:j+1]))
            # Each replay starts BEFORE the first post-entry observations. At the
            # tenth sample past entry its model is the one available at entry.
            if j+10<len(st):
                case['first_2s_replay_R_norm']=np.sqrt(au['replayMSE_R'][j+10])
                case['first_2s_replay_M_norm']=np.sqrt(au['replayMSE_M'][j+10])
        for aidx,arc in enumerate(g[:2],1):
            hit=np.flatnonzero(st>=arc[1])
            if hit.size:
                i=hit[0];case[f'arc{aidx}_alpha_entry']=z['alpha'][i];case[f'arc{aidx}_actual_entry']=z['actual'][i]
                case[f'arc{aidx}_M_weight_entry']=au['physicalWeight'][i]
    if is_new and job['family']=='E4':
        rows=np.asarray(d['retreatForks']).reshape(-1,8)
        for start in np.unique(rows[:,0]):
            a=rows[rows[:,0]==start];valid=len(a)==17 and abs(a[-1,1]-start-3.2)<1e-7
            if valid:
                real=100*metrics(a[:,4]);hold=100*metrics(a[:,5]);delta=real-hold
            else:real=hold=delta=np.nan
            withdrawals.append(dict(**k,start_s=start,turn=int(a[0,2]),peak_alpha=a[0,3],released_alpha=a[0,6],
                                    complete=int(valid),as_driven_cm=real,hold_1s_cm=hold,harm_cm=delta,
                                    harmful_gt_1cm=int(delta>1),beneficial_gt_1cm=int(delta< -1)))
        own=[w for w in withdrawals if all(w[f]==k[f] for f in keys)]
        case.update(retreats=len(own),complete_retreats=sum(a['complete'] for a in own),harmful=sum(a['harmful_gt_1cm'] for a in own),
                    beneficial=sum(a['beneficial_gt_1cm'] for a in own))
    if mode=='legacyReplay':
        base=baseline/job['family']/job['scene']/str(job['seed'])/'dynamic'
        orig=loadmat(base/'trajectory.mat',simplify_cells=True);ref=np.array(orig['trace'])
        # Wall-clock duration varies; all other fields, including commands, truth,
        # authority diagnostics and learner counts, are compared to the archived trip.
        cols=[i for i,s in enumerate(d['names']) if s not in ('totalMs','mheMs')]
        np.testing.assert_allclose(ref[:,cols],np.array(d['trace'])[:,cols],atol=1e-9,rtol=1e-10,equal_nan=True)
    if is_new and job['family'] in ('GJ','large','E4'):
        b=baseline/job['family']/job['scene']/str(job['seed'])/('dynamic' if job['family']=='E4' else 'half')
        rd=loadmat(b/'trajectory.mat',variable_names=['reference','gates','trace'],simplify_cells=True)
        assert np.array_equal(rd['reference'],d['reference']) and np.array_equal(rd['gates'],d['gates'])
        np.testing.assert_allclose(rd['trace'][0,:8],d['trace'][0,:8],atol=1e-12)
    cases.append(case)

for j in plan:
    if j['stage']>stage_limit:continue
    common=Path(j['family'])/j['scene']/str(j['seed'])
    read_trial(j,j['mode'],study/'runs'/common/j['mode'],True)
    compare={'GJ':('half','dynamic'),'large':('half','dynamic'),'E4':('model','dynamic'),'zeroStraight':()}[j['family']]
    for a in compare:read_trial(dict(j,arm=a),a,baseline/common/a,False)
groups=[]
for family,mode in timings:
    cs=[c for c in cases if c['family']==family and c['mode']==mode]
    row=dict(family=family,mode=mode,planned=len(cs))
    for field in ['complete','retained','planned_exits','observed_turns','covered_arcs','first_success','first_turn_reached_exit',
                  'first_exit_retained','ticks','scored_ticks','probe_bursts','probe_ticks','probe_delivered_ticks','burst_before_first',
                  'retreats','complete_retreats','harmful','beneficial','fallbacks','mhe_invalid','rl_invalid',
                  'amplitude_violations','slew_violations','alpha_slew_violations','warm_violations','deadline_misses']:
        if field in cs[0]:row[field]=sum(c.get(field,0) for c in cs)
    for field in ['whole_RMS_cm','arc_RMS_cm','turn_RMS_cm','exit_RMS_cm','stable_RMS_cm','first_arc_cm','second_arc_cm','first_peak_cm',
                  'straight_peak_cm','first_2s_replay_R_norm','first_2s_replay_M_norm','load_delta_cm','arc1_alpha_entry','arc2_alpha_entry']:
        if field in cs[0]:row[field]=scoring.mean([c.get(field,np.nan) for c in cs])
    for field in ['max_mix_probe_error','echo_error','whole_peak_cm']:
        if field in cs[0]:row[field]=max(c[field] for c in cs)
    row['p95_ms']=np.percentile(np.concatenate(timings[family,mode]),95)
    groups.append(row)
for name,rows in [('groups',groups),('cases',cases),('turns',turns),('incidents',incidents),('shock_forks',load_forks),('withdrawal_forks',withdrawals)]:
    csvfile(name,rows)
dump('groups',groups)
for g in groups:
    print(g['family'],g['mode'],f"{g['complete']}/{g['planned']}",f"exit={g['retained']}/{g['planned_exits']}",f"arc={g['arc_RMS_cm']:.3f} whole={g['whole_RMS_cm']:.3f}",f"retreat/harm={g.get('retreats','-')}/{g.get('harmful','-')}")

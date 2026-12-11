"""Independent arithmetic/configuration audit of saved closed-loop arrays."""
from pathlib import Path
import csv
import hashlib
import json
import math
import sys
import time
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/mhe_prior_closed_loop_20261023'

def read(path):
    return json.loads(path.read_text())

def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda: f.read(1024*1024), b''):
            h.update(b)
    return h.hexdigest()

def table(path):
    return np.atleast_1d(np.genfromtxt(path, delimiter=',', names=True, encoding='utf-8-sig'))

def path_pose(path, station):
    segments = path['segments']
    xs, ys, headings, curvatures = [], [], [], []
    for s in station:
        if s >= path['totalLength']:
            x, y, psi = path['endPose']
            ds = s-path['totalLength']
            xs.append(x+ds*math.cos(psi)); ys.append(y+ds*math.sin(psi))
            headings.append(psi); curvatures.append(0)
            continue
        segment = segments[0]
        for item in segments:
            if s >= item['s0']:
                segment = item
        ds = s-segment['s0']; k = segment['kappa']; psi0 = segment['psi0']
        psi = psi0 + k*ds
        if k == 0:
            x=segment['X0']+ds*math.cos(psi0); y=segment['Y0']+ds*math.sin(psi0)
        else:
            x=segment['X0']+(math.sin(psi)-math.sin(psi0))/k
            y=segment['Y0']-(math.cos(psi)-math.cos(psi0))/k
        xs.append(x); ys.append(y); headings.append(psi); curvatures.append(k)
    return tuple(np.asarray(a, dtype=float) for a in (xs, ys, headings, curvatures))

def main():
    start=time.time()
    manifest=read(OUT/'manifest.json'); attempts=read(OUT/'attempts.json')
    launch=read(OUT/'launch.json'); closed=read(OUT/'numerical_work_closed.json')
    assert len(manifest)==18 and len(attempts)<=18
    assert [a['case_id'] for a in attempts] == list(range(1,len(attempts)+1))
    assert closed['elapsed_seconds']<=3600
    for item in read(OUT/'frozen_sources.json'):
        assert digest(ROOT.parent/item['path'])==item['sha256'], item['path']
    maximum_error=0.0; maximum_truth_error=0.0; records=[]; declarations={}
    for attempt in attempts:
        number=attempt['case_id']; case=OUT/f'case_{number:02d}'
        assert attempt['elapsed_seconds']<=attempt['wall_limit_seconds']+3
        assert attempt['finished_unix']<=launch['deadline_unix']+3
        if not (case/'summary.json').is_file():
            records.append(dict(case_id=number,arm=attempt['arm'],speed_mps=attempt['speed_m_s'],
                payload_kg=attempt['payload_kg'],analysis_status=attempt['status'],
                performance_comparison_eligible=False)); continue
        summary=read(case/'summary.json')
        records.append(summary)
        if summary['analysis_status']!='COMPLETED':
            continue
        d=read(case/'predeclared.json'); declarations[number]=d
        assert d['case_id']==number and d['arm']==attempt['arm']
        assert d['speed_mps']==attempt['speed_m_s'] and d['payload_kg']==attempt['payload_kg']
        assert d['requested_duration_s']==attempt['duration_s']
        assert d['random_seed']==2026082501 and d['sensor_profile']=='SENS-IDEAL-SYNC'
        assert d['initial_reference_station_m']==2 and d['initial_errors']=={'ey':0.4,'ePsi':0}
        assert d['shadow_options']['stop_at_path_end']
        assert abs(d['path']['totalLength']-(50+5.2*math.pi))<1e-9
        assert summary['truth_isolation_verified']
        assert summary['actual_controller_snapshot_sha256']==d['nominal_snapshot_sha256']
        assert summary['actual_weights']==d['weights']
        assert abs(summary['actual_plant']['payload_kg']-attempt['payload_kg'])<1e-9
        data=table(case/'tracking_series.csv')
        assert np.all(np.isfinite(data['ey_truth_m'])) and np.all(np.diff(data['time_s'])>0)
        assert data['time_s'][0]==0, 'Start-up error must be scored.'
        expected_mode={'FIXED':'none','JOINT':'joint','STATE_MARGINAL':'state_marginal'}[attempt['arm']]
        assert summary['parameter_penalty_mode']==expected_mode
        for label,mask in [('full',np.ones(data.size,dtype=bool)),
                           ('straight',abs(data['kappa_at_true_s_per_m'])<1e-12),
                           ('curve',abs(data['kappa_at_true_s_per_m'])>=1e-12)]:
            ey=data['ey_truth_m'][mask]; ep=data['epsi_truth_rad'][mask]
            assert summary[label]['sample_count']==len(ey)
            if len(ey)==0:
                assert not summary[label]['available']; continue
            expected={'ey_rmse_m':np.sqrt(np.mean(ey**2)),
                      'ey_p95_abs_m':np.quantile(abs(ey),.95),
                      'ey_peak_abs_m':max(abs(ey)),
                      'epsi_rmse_rad':np.sqrt(np.mean(ep**2))}
            for key,value in expected.items():
                error=abs(float(value)-summary[label][key]); maximum_error=max(maximum_error,error)
                assert error<=1e-9, (number,label,key,error)
        # Reconstruct control-point pose from independently read raw Plant channels.
        raw=np.loadtxt(case/'truth_raw.csv',delimiter=',',ndmin=2)
        t=data['time_s']; tx=raw[:,0]
        x=np.interp(t,tx,raw[:,1]); y=np.interp(t,tx,raw[:,2])
        psi=np.interp(t,tx,np.unwrap(raw[:,3])); lr=np.interp(t,tx,raw[:,40])
        xc=x+(4-lr)*np.cos(psi); yc=y+(4-lr)*np.sin(psi)
        xr,yr,pr,kr=path_pose(d['path'],data['s_truth_m'])
        ey=-(xc-xr)*np.sin(pr)+(yc-yr)*np.cos(pr)
        ep=np.arctan2(np.sin(psi-pr),np.cos(psi-pr))
        error=max(float(max(abs(ey-data['ey_truth_m']))),float(max(abs(ep-data['epsi_truth_rad']))))
        maximum_truth_error=max(maximum_truth_error,error)
        assert error<=1e-9, (number,'Truth reconstruction',error)
        assert np.max(abs(kr-data['kappa_at_true_s_per_m']))<=1e-12
    pairs=[]
    byid={s['case_id']:s for s in records}
    for base in range(1,19,3):
        ids=(base,base+1,base+2)
        if not all(i in declarations for i in ids): continue
        fd,jd,cd=[declarations[i] for i in ids]
        for key in ('speed_mps','payload_kg','requested_duration_s','random_seed','path',
                    'nominal_snapshot_sha256','weights','initial_errors','initial_reference_station_m'):
            assert fd[key]==jd[key]==cd[key], (base,key)
        jc=byid[base+1]['mhe']['config'].copy(); cc=byid[base+2]['mhe']['config'].copy()
        assert jc.pop('arrivalPenaltyMode')=='joint' and cc.pop('arrivalPenaltyMode')=='state_marginal'
        assert jc==cc, 'MHE differs beyond approved arrival mode.'
        f,j,c=[byid[i] for i in ids]
        paired={'speed_mps':cd['speed_mps'],'payload_kg':cd['payload_kg'],
                'all_three_complete_and_successful':all(s['performance_comparison_eligible'] for s in (f,j,c)),
                'candidate_vs_original_eligible':j['performance_comparison_eligible'] and c['performance_comparison_eligible'],
                'candidate_vs_fixed_eligible':f['performance_comparison_eligible'] and c['performance_comparison_eligible']}
        for prefix,s in [('fixed',f),('original',j),('candidate',c)]:
            paired[prefix+'_rmse_m']=s['full']['ey_rmse_m']
            paired[prefix+'_peak_m']=s['full']['ey_peak_abs_m']
            paired[prefix+'_heading_rmse_deg']=math.degrees(s['full']['epsi_rmse_rad'])
        for name,b in [('original',j),('fixed',f)]:
            reference=b['full']['ey_rmse_m']; candidate=c['full']['ey_rmse_m']
            paired['candidate_vs_'+name+'_rmse_change_percent']=100*(candidate-reference)/reference if reference>1e-12 else None
        pairs.append(paired)
    write(OUT/'comparison.json',pairs)
    if pairs:
        with (OUT/'comparison.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(pairs[0]));w.writeheader();w.writerows(pairs)
    fields=['case_id','arm','speed_mps','payload_kg','analysis_status','outcome_status',
            'path_completion_percent','performance_comparison_eligible','failure_reason']
    with (OUT/'case_summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
        w.writerows({k:s.get(k) for k in fields} for s in records)
    write(OUT/'audit.json',{'passed':True,'attempts':len(attempts),
        'analyzed_cases':len(declarations),'complete_paired_scenarios':len(pairs),
        'maximum_metric_recalculation_error':maximum_error,
        'maximum_truth_pose_reconstruction_error':maximum_truth_error,
        'all_sources_frozen':True,'additional_optimizations':0,'conclusion_allowed':False,
        'audit_seconds':time.time()-start,'completed_unix':time.time(),
        'within_original_deadline':time.time()<=launch['deadline_unix']})
    print(json.dumps({'audited_cases':len(declarations),'pairs':pairs},ensure_ascii=False),flush=True)

if __name__=='__main__':
    try:
        main()
    except Exception as error:
        write(OUT/'audit_failure.json',{'error':repr(error),'time_unix':time.time(),
            'additional_optimizations':0})
        raise

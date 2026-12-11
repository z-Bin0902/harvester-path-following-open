"""Cross-check matrix completeness, source identities, prior sensitivity and H-path reproduction."""
from collections import Counter
from functools import lru_cache
import sys
import json
from pathlib import Path
import numpy as np
import h5py
from score_final import ARMS, ROOT, OUT, SOURCES, POLICY, inventory, table, series, native_error
from launch_final import hashfile, write

def load(f):return json.loads(f.read_text())

@lru_cache(maxsize=20)
def frozen_cost(arm,low,level):
    alias=('fg' if low else 'f') if arm=='fixed' else ('mpg' if low else 'mp5h')
    n=13 if low else 16
    ref=ROOT/'results/mpc_confirm_c1_20261028/matrix'/f'{alias}_k{level}_s{n:02d}'/'predeclared.mat'
    with h5py.File(ref) as h:
        w=h['declaration/run_context/weights']
        return alias,{k:w[k][()].item() for k in w}

def verify_mpc_config(root,scene,arm,summary):
    level=scene['controller_level'];alias,expected=frozen_cost(arm,scene['speed_mps']<=1.25,level)
    with h5py.File(root/'run.mat') as h:
        declared=h['decl/run_context/weights']
        assert all(declared[k][()].item()==v for k,v in expected.items())
        if summary['known']:
            applied=h['r/meta/controller_summary']
            assert all(applied['weights/'+k][()].item()==v for k,v in expected.items())
            assert applied['sample_period_s'][()].item()==.2
            assert applied['prediction_horizon'][()].item()==13 and applied['control_horizon'][()].item()==13
            p=summary['mpc_prior'];slower=level in (2,4);offset=level in (3,4)
            assert np.allclose(p['actuator'],[1.5 if slower else 2.217,.9 if slower else .565,np.deg2rad(1.5) if offset else 0,np.deg2rad(16)],rtol=0,atol=1e-12)
            assert p['nominal_mass_kg']==7800 and not applied['runtime_truth_reads_allowed'][()].item()
            assert summary['mhe']['enabled']==(arm=='mhe')
    return alias

def go():
    cases,member,loc=inventory()
    for out in SOURCES:
        p=load(out/'protocol.json');done=load(out/'done.json');assert done['fresh_runs']==3*sum(source==out for source,_ in loc.values())
        for path,digest in p['inputs'].items():assert hashfile(ROOT/path)==digest,path
        pool=out.parent if p.get('workers_shared_with_parent') else out
        workers=load(pool/'workers/current.json')['folders'];end_file=Path(workers[0]).parent/'end.json'
        if end_file.exists():assert all(x==0 for x in load(end_file)['codes'])
    H=member['omegaH'];h_by={i:tag.removesuffix('_aligned') for tag,i in H.items()}
    repeats=[];audit=[];fail=[];prior=[];rounding=[];config_counts=Counter()
    for i,c in cases.items():
        for a in ARMS:
            out,lock=loc[i];f=out/'runs'/i/a;d=load(f/'result.json');assert d['study_hash']==lock and d['policy_sha256']==POLICY
            assert (f/'run.mat').is_file() and any(load(p).get('ok') for p in f.glob('ack*.json'))
            native=f/'run.mat'
            if a!='rl':
                mode=verify_mpc_config(f,c,a,d)
                config_counts[(a,mode,c['controller_level'],d['known'])]+=1
            if out==OUT/'wave_exact':
                with h5py.File(native) as h:
                    for field in ('slow_phase','fast_phase'):
                        assert abs(h['decl/scene/'+field][()].item()-c[field])<=np.spacing(max(1.,abs(c[field])))
                initial=OUT/'runs'/i/a
                if (initial/'result.json').is_file():
                    entry=dict(id=i,arm=a,preliminary_file=str((initial/'run.mat').relative_to(OUT)),
                               authoritative_file=str(native.relative_to(OUT)),preliminary_complete=load(initial/'result.json')['complete'],final_complete=d['complete'])
                    if d['known'] and (initial/'series.csv').exists():
                        x=series(initial);y=series(f);n=min(len(x),len(y))
                        entry['common_samples']=n
                        entry['largest_common_ey_difference_cm']=100*float(np.max(np.abs(x['ey_truth_m'][:n]-y['ey_truth_m'][:n])))
                    rounding.append(entry)
            if d['known']:
                with h5py.File(native,'r') as z:
                    limits=[np.rad2deg(z['r/analysis_meta/'+k][()].item()) for k in ('uMax','rateMax','deltaPhysicalMax','physicalRateMax')]
                    assert np.allclose(limits,[32,16,33,16],rtol=0,atol=1e-7),(i,a,limits)
                    assert z['r/meta/truth_isolation_wiring_verified'][()].item()==1
            if not d['complete']:
                typ,msg,ts=native_error(f,d) if not d['known'] else (d['termination'],'',d['logical_time_s'])
                fail.append(dict(id=i,arm=a,path=c['path'],speed_mps=c['speed_mps'],cause=typ,known=d['known'],reported_stop_s=ts,message=msg,raw=str(native.relative_to(OUT))))
            if i in h_by:
                alias={'rl':'trained','mhe':'mhe','fixed':'fixed'}[a];src=ROOT/'results/rl13_shared_omega_20261130/test/aligned'/h_by[i]/alias
                old=load(src/'result.json');q=dict(id=i,arm=a,old_completed=old['complete'],new_completed=d['complete'],old_logged=(src/'series.csv').exists(),new_logged=d['known'],same_rows=False,identical=False)
                if q['old_logged'] and q['new_logged']:
                    assert not native.samefile(src/'run.mat')
                    x=series(f);y=series(src);q['same_rows']=len(x)==len(y)
                    n=min(len(x),len(y))
                    for k in ('ey_truth_m','delta_cmd_rad','s_truth_m'):
                        q['max_common_'+k]=float(np.max(abs(x[k][:n]-y[k][:n])))
                    q['identical']=bool(q['same_rows'] and all(np.array_equal(x[k],y[k]) for k in x.dtype.names))
                repeats.append(q)
            audit.append(dict(id=i,arm=a,sha256=hashfile(native),bytes=native.stat().st_size))
    for tag,base in member['predictor'].items():
        if not tag.startswith('K0_'):continue
        x=series(loc[base][0]/'runs'/base/'rl')
        for k in range(1,5):
            ident=member['predictor']['K'+str(k)+tag[2:]];z=series(loc[ident][0]/'runs'/ident/'rl');assert len(z)==len(x)
            err=float(np.max(abs(x['ey_truth_m']-z['ey_truth_m'])));act=float(np.max(abs(x['delta_cmd_rad']-z['delta_cmd_rad'])))
            prior.append(dict(id=ident,base=base,controller_level=k,delta_ey_m=err,delta_command_rad=act))
    table(OUT/'native_files.csv',audit);table(OUT/'reproduction_H.csv',repeats);table(OUT/'predictor_only_rl.csv',prior)
    table(OUT/'wave_exact/precision_comparison.csv',rounding)
    table(OUT/'frozen_mpc_configurations.csv',[dict(arm=a,profile=alias,predictor_level=lev,native_log=logged,runs=count)
        for (a,alias,lev,logged),count in sorted(config_counts.items())])
    table(OUT/'early_terminations.csv',fail,fields=['id','arm','path','speed_mps','cause','known','reported_stop_s','message','raw'])
    write(OUT/'native_verification.json',dict(new_raw=len(audit),unique_sha256=len({r['sha256'] for r in audit}),all_input_hashes_verified=True,
        total_native_bytes=sum(r['bytes'] for r in audit),verified_frozen_mpc_configurations=sum(config_counts.values()),H_records=len(repeats),H_both_logged=sum(r['old_logged'] and r['new_logged'] for r in repeats),
        H_identical_series=sum(r['identical'] for r in repeats),H_changed_completion=sum(r['old_completed']!=r['new_completed'] for r in repeats),
        H_max_common_ey_m=max(r.get('max_common_ey_truth_m',0.) for r in repeats),unrounded_wave_cases=sum(c['force_n']!=0 for c in cases.values()),
        preliminary_rounded_runs=len(rounding),largest_preliminary_difference_cm=max((r.get('largest_common_ey_difference_cm',0.) for r in rounding),default=0.),
        predictor_only_rl_max_ey_m=max(r['delta_ey_m'] for r in prior),predictor_only_rl_max_command_rad=max(r['delta_command_rad'] for r in prior),
        terminations_by_cause=dict(Counter(r['cause'] for r in fail))))
    print('Verified',len(audit),'fresh native files and',len(repeats),'archived comparisons.',flush=True)
if __name__=='__main__':go()

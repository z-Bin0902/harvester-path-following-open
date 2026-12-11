"""Score every planned exit, and replay the stored quadratic value and steering policy."""
import csv
from pathlib import Path
import h5py
import numpy as np
from study_fast import OUT, pool, write


def table(path, rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def replay(folder,p,ru):
    with h5py.File(folder/'run.mat') as f:
        ticks=f['ticks'][:].T
        x=f['features'][:].T
        k0=f['initialK'][:].reshape(-1)
        versions=ticks[:,10].astype(int)
        initial=versions==0
        wanted=np.empty(len(ticks))
        wanted[initial]=x[initial]@k0-ticks[initial,5]+ticks[initial,6]
        max_value=0.; max_bellman=0.
        for version in range(1,int(max(versions))+1):
            entry=f[f['matrices'][version-1,0]]
            K=entry['K'][:].reshape(-1)
            P=entry['P'][:].T
            # Check the recursion for the first, middle and last policy improvement of each drive.
            if version in {1,(max(versions)+1)//2,max(versions)}:
                A=entry['A'][:].T; B=entry['B'][:].T
                Q=np.zeros_like(A); Q[0,0]=p['qy']; Q[1,1]=p['qh']
                wv=p.get('course_weight',0)
                C=A[0,:].copy(); C[0]-=1; C/=.2; D=B[0,0]/.2
                Q+=wv*np.outer(C,C); N=wv*D*C; R=ru+wv*D**2
                G=np.zeros_like(P); gamma=p['gamma']
                for _ in range(p['horizon']):
                    w=N+gamma*B.T@G@A
                    gain=w/(R+(gamma*B.T@G@B).item())
                    G=Q+gamma*A.T@G@A-w.T@gain
                    G=(G+G.T)/2
                max_bellman=max(max_bellman,float(np.max(abs(P-G))),float(np.max(abs(K-gain))))
            use=versions==version
            wanted[use]=-x[use]@K+ticks[use,6]
            if use.any():
                val=-np.einsum('ij,jk,ik->i',x[use],P,x[use])
                max_value=max(max_value,float(np.max(abs(val-ticks[use,11]))))
        assert np.all(np.isnan(ticks[initial,11]))
        step=np.deg2rad(3.2); bound=np.deg2rad(32.)
        norm=ticks[:,13]*np.clip(wanted/step,-1,1)
        cmd=np.clip(ticks[:,5]+step*norm,-bound,bound)
        de=float(np.max(abs(cmd-ticks[:,8])))
        assert max_value<1e-7 and max_bellman<1e-7 and de<1e-10
        return ticks,k0,[de,max_value,max_bellman]


def summarize():
    pool.OUT=OUT; p=pool.read(OUT/'protocol.json'); selection=pool.read(OUT/'selection.json')
    ru=selection['selected_ru']; p['learner']['course_weight']=selection.get('selected_course_weight',0)
    results=[]; turns=[]; raw={}; metrics=[]; common={}
    for sc in p['scenes']:
        for seed in p['seeds']:
            key=(sc['id'],seed)
            family={}
            for rule in p['budgets']:
                folder=OUT/'runs/formal'/key[0]/str(seed)/rule
                native=pool.read(folder/'result.json'); score=pool.measure(folder)
                ts,k0,delta=replay(folder,p['learner'],ru); metrics.append(delta)
                assert native['known'] and native['command_error']<1e-10
                totals=native['violations']
                ok=score['complete'] and score['rms']<=p['decision']['whole_rms_cm'] and all(
                    t['arc'] is not None and t['arc']<=p['decision']['each_arc_rms_cm'] and t['retained']
                    for t in score['turns']) and sum(totals)==0 and native['fallback']==0 and native['faults']==0
                row=dict(case=key[0],seed=seed,rule=rule,complete=score['complete'],reason=native['reason'],
                         accepted=ok,planned_exits=score['planned'],observed_exits=sum(t['observed'] for t in score['turns']),
                         retained=score['retained'],rms_cm=score['rms'],arc_cm=score['arc'],updates=score['updates'],
                         first_update_s=native['first_update_s'] or None,last_update_s=native['last_fit_s'] or None,
                         fit_samples=native['fit_samples'],steps=native['steps'],stop_s=native['stop_s'],
                         fault=native['faults'],fallback=native['fallback'],cmd_angle_viol=totals[0],
                         cmd_rate_viol=totals[1],act_angle_viol=totals[2],act_rate_viol=totals[3],
                         source=str(folder.relative_to(OUT)))
                results.append(row)
                for t in score['turns']: turns.append(dict(case=key[0],seed=seed,rule=rule,**t))
                family[rule]=(ts,k0);raw[(*key,rule)]=score
            full,k_initial=family['online']
            for rule,(ts,k0) in family.items():
                assert np.array_equal(k0,k_initial)
                budget=p['budgets'][rule]; n=min(len(ts),len(full))
                identical_to=2-1e-5 if rule=='none' else budget
                if rule in ['turn_in','turn_out']:
                    t=raw[(*key,rule)]['turns'][0]
                    stop=t['turn_in_s' if rule=='turn_in' else 'turn_out_s']
                    identical_to=(stop+(6 if rule=='turn_out' else 0)-.21) if stop is not None else 1e6
                keep=ts[:n,0]<=identical_to+1e-8
                assert keep.any()
                assert np.allclose(ts[:n,:9][keep],full[:n,:9][keep],atol=2e-10,rtol=0)
                if rule in ('s02','s06','s20'):
                    assert max(ts[:,10])<=budget/2
                common[rule]=common.get(rule,0)+1
    summaries=[]
    for rule in p['budgets']:
        rows=[s for s in results if s['rule']==rule]
        completed=[s for s in rows if s['complete']]
        def avg(key):
            return float(np.mean([s[key] for s in completed])) if completed else None
        pass_routes=sum(sum(s['accepted'] for s in rows if s['case']==sc['id'])>=2 for sc in p['scenes'])
        summaries.append(dict(rule=rule,n=len(rows),complete=len(completed),accepted=sum(s['accepted'] for s in rows),
             routes_majority=pass_routes,retained=sum(s['retained'] for s in rows),exits=sum(s['planned_exits'] for s in rows),
             observed=sum(s['observed_exits'] for s in rows),mean_rms_cm=avg('rms_cm'),mean_arc_cm=avg('arc_cm'),
             min_updates=min(s['updates'] for s in rows),max_updates=max(s['updates'] for s in rows)))
    table(OUT/'scores/runs.csv',results); table(OUT/'scores/turns.csv',turns); table(OUT/'scores/budgets.csv',summaries)
    pairs=[]
    for sc in p['scenes']:
        for seed in p['seeds']:
            a,b=(raw[sc['id'],seed,r]['turns'][1] for r in ('turn_in','turn_out'))
            pair=dict(case=sc['id'],seed=seed)
            for j,t in (('entry_stop',a),('exit_stop',b)):
                pair.update({j+'_'+k:t[k] for k in ('rms','arc','retained','seconds')})
            pairs.append(pair)
    table(OUT/'scores/second_turn_pairs.csv',pairs)
    errors=[pool.read(OUT/r['source']/'result.json')['command_error'] for r in results]
    write(OUT/'verification.json',dict(runs=len(results),paired_prefixes=common,
            max_replayed_command_difference_rad=float(np.max(metrics,axis=0)[0]),
            max_replayed_value_difference=float(np.max(metrics,axis=0)[1]),
            max_replayed_bellman_difference=float(np.max(metrics,axis=0)[2]),
            max_native_command_difference_rad=max(errors)))
    return summaries


if __name__=='__main__':
    import sys
    if sys.argv[1:]==['course']:
        OUT=OUT/'course'
    for r in summarize(): print(r)

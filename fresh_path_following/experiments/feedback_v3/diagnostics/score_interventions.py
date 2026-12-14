from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from evaluate import *
rows=[]
for r in [226381,267193]:
    for s in GROUPS['new'][1]:
        scene='r%d_shock'%r
        base=load(HERE/'runs/new'/scene/str(s)/'joint')
        t=base[0]['trace'];g=base[0]['gates'][4]
        i=int(np.flatnonzero((t[:,1]>=g[0])&(base[0]['additional'][:,1]<2))[0])
        assert t[i,1]<g[2]
        for mode in ['joint','speedOnly','turnOnly','neither']:
            file=Path('runs/attribution')/scene/str(s)/mode/'trajectory.mat';f=HERE/file
            d,o=load(f.parent);a=d['trace'];n=len(a);k=len(t) if mode=='joint' else i
            cols=np.r_[0:35,37:61];eq(a[:k,cols],t[:k,cols]);eq(d['paramsLog'][:k],base[0]['paramsLog'][:k])
            eq(a[i,:14],t[i,:14]);eq(a[:i+1,40:42],t[:i+1,40:42])
            eq(a[1:,11],a[:-1,15]);close(a[:,17],0)
            assert np.max(np.abs(a[:,15]))<=1.05+1e-9 and np.max(np.abs(a[:,45]))<=.105+1e-9
            assert o['complete'] and o['mode']==mode
            m,v=metrics({},d,o);arc=(a[:,1]>=g[1])&(a[:,1]<g[2]);z=d['additional'][:,1];seg=slice(i,i+40)
            rows.append(dict(route=r,seed=s,mode=mode,at_s=a[i,0],initial_ey_cm=100*a[i,2],v_initial=a[i,40],
              u_initial=a[i,15],ref_initial=z[i],mid_initial=d['longitudinal'][i,0],
              avg_mid_8s=d['longitudinal'][seg,0].mean(),mean_v_8s=a[seg,40].mean(),mean_speedI_8s=d['longitudinal'][seg,1].mean(),
              min_v_8s=a[seg,40].min(),max_v_8s=a[seg,40].max(),slow_8s=sum(z[seg]<2),
              arc5_cm=v[4]['arc_RMS_cm'],peak5_cm=v[4]['turn_peak_cm'],retained5=v[4]['retained'],
              exit5_cm=v[4]['exit_RMS_cm'],joint5=v[4]['joint'],arc6_cm=v[5]['arc_RMS_cm'],joint6=v[5]['joint'],
              full_cm=m['whole_RMS_cm'],duration_s=m['duration_s'],mat=str(file),mat_sha256=sha(f),json_sha256=sha(f.with_name('outcome.json'))))
x=save('interventions',rows)
for key,y in x.groupby(['route','seed']):
    c=y.set_index('mode')
    eq(c.loc['joint','u_initial'],c.loc['turnOnly','u_initial'])
    eq(c.loc['speedOnly','u_initial'],c.loc['neither','u_initial'])
    eq(c.loc['joint','ref_initial'],c.loc['speedOnly','ref_initial'])
    assert c.loc['turnOnly','ref_initial']==c.loc['neither','ref_initial']==2
q=x.groupby('mode').agg(n=('route','size'),rms5=('arc5_cm','mean'),peak5=('peak5_cm','mean'),ret5=('retained5','sum'),exit5=('exit5_cm','mean'),joint5=('joint5','sum'),rms6=('arc6_cm','mean'),joint6=('joint6','sum'),full=('full_cm','mean'),duration=('duration_s','mean'),mid8=('avg_mid_8s','mean'),v8=('mean_v_8s','mean'),low8=('min_v_8s','mean'),high8=('max_v_8s','mean'),integ8=('mean_speedI_8s','mean')).reset_index()
save('intervention_groups',q);print(q.round(3).to_string(index=False))

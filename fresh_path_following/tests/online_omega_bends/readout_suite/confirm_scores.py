"""Measure causal clean second-turn readouts without counting evaluation as training."""
from pathlib import Path
import sys
import numpy as np
import h5py

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from analyze import case, OUT, read, arr, at, mag, table, write

def run():
    protocol=read(OUT/'protocol.json');confirm=read(OUT/'readout_protocol.json')
    cases=[];turnrows=[];pairs=[];maxdiff=0.
    for scene in confirm['routes']:
        for seed in confirm['seeds']:
            groups={}
            for group in confirm['groups']:
                folder=OUT/f'runs/readout/{scene["id"]}/s{seed}/{group}'
                score,turns,trace=case(folder,protocol,'readout',True)
                score.update(group=group,seed=seed);cases.append(score)
                for turn in turns:turn.update(group=group,seed=seed);turnrows.append(turn)
                groups[group]=(score,turns,trace)
                if score.get('first_gate_s') is not None:
                    mask=trace['ticks'][:,0]>score['first_gate_s']+1e-8
                    assert mag(trace['ticks'][mask,8])<1e-12
            for parent,learned in [('P0','P1'),('T0','T1'),('P0','T0'),('P0','T1')]:
                base,bt,bx=groups[parent];score,ts,dat=groups[learned]
                row=dict(case=scene['id'],seed=seed,pair=learned+'-'+parent,complete=score['complete'] and base['complete'])
                if parent[0]==learned[0] and base.get('first_gate_s') is not None and score.get('first_gate_s') is not None:
                    ma=dat['t']<=score['first_gate_s']+1e-8;mb=bx['t']<=base['first_gate_s']+1e-8
                    assert np.array_equal(dat['t'][ma],bx['t'][mb])
                    diff=max(mag(dat['phy'][ma]-bx['phy'][mb]),mag(dat['command'][ma]-bx['command'][mb]))
                    assert diff<1e-7;maxdiff=max(maxdiff,diff);row['prefix_difference']=diff
                for k in ['whole_rms_cm','arc_rms_cm','switch_rms_cm']:
                    if score.get(k) is not None and base.get(k) is not None:row[k+'_delta']=score[k]-base[k]
                for k in ['turn_rms_cm','arc_rms_cm','turn_max_cm','exit_rms_cm','switch_rms_cm']:
                    if ts[1].get(k) is not None and bt[1].get(k) is not None:row['b2_'+k+'_delta']=ts[1][k]-bt[1][k]
                row['b2_new']=int(bool(ts[1]['retained']) and not bt[1]['retained'])
                row['b2_lost']=int(bool(bt[1]['retained']) and not ts[1]['retained'])
                pairs.append(row)
    agg=[]
    for group in confirm['groups']:
        data=[r for r in cases if r['group']==group];second=[r for r in turnrows if r['group']==group and r['turn']==2]
        row=dict(group=group,complete=sum(r['complete'] for r in data),runs=len(data),planned=2*len(data),
                 retained=sum(r.get('retained',0) for r in data),b2_retained=sum(bool(r['retained']) for r in second))
        for prefix,ls,keys in [('',data,['whole_rms_cm','arc_rms_cm']),('b2_',second,['turn_rms_cm','arc_rms_cm','exit_rms_cm','turn_max_cm'])]:
            for k in keys:
                vals=[r[k] for r in ls if r.get(k) is not None];row[prefix+k]=float(np.mean(vals)) if vals else None
        agg.append(row)
    path=OUT/'scores';path.mkdir(exist_ok=True)
    for name,rows in [('readout_cases',cases),('readout_turns',turnrows),('readout_pairs',pairs),('readout_summary',agg)]:
        table(path/(name+'.csv'),rows)
    write(OUT/'readout_verification.json',dict(native_runs=len(cases),same_parent_pairs=2*len(confirm['routes'])*len(confirm['seeds']),
          complete=sum(r['complete'] for r in cases),max_first_gate_state_and_command_difference=maxdiff,
          readout_exploration_zero_verified=True,incidents=[r['path'] for r in cases if not r['complete'] or r['violations'] or r['faults'] or r['fallback']]))
if __name__=='__main__':run()

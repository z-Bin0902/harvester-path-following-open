"""Score S-connectors and length-matched straight connectors at the same reference stations."""
import itertools
import json
import numpy as np
from readout import OUT,readjson,road,saved,score,project,cm_rms,csvwrite,group


def analyze():
    p=readjson(OUT/'protocol.json');home=OUT/'geometry_check';rows=[];pairs=0;maximum=0.
    for g in p['evaluation_geometries']:
        tag=f'r{g}_6';base,gates=road(tag);folder=home/'roads'/tag
        other=np.loadtxt(folder/'reference.csv',delimiter=',');intervals=np.loadtxt(folder/'changed_segments.csv',delimiter=',')
        assert np.array_equal(other[:,0],base[:,0]) and np.array_equal(other[other[:,0]<intervals[0,0]],base[base[:,0]<intervals[0,0]])
        for mode,seed in itertools.product(['base','mechanical'],p['initialization_seeds']):
            common=None
            for layout,directory,ref in [('S',OUT,base),('straight',home,other)]:
                file=directory/'runs'/tag/mode/'io'/str(seed)/'run.mat'
                r,_,_,_=score(file,(ref,gates));a=saved(file,['fine','projection','t','state','cmd'])
                station,ey=project(a['fine'],np.interp(a['fine'][:,0],a['t'],a['projection'][:,0]),ref)
                mask=np.zeros(len(station),bool)
                for start,length in intervals:mask|=(station>=start)&(station<start+length)
                prefix=np.column_stack((a['state'],a['cmd']))[a['projection'][:,0] < intervals[0,0]-18.]
                if common is not None:
                    assert common.shape==prefix.shape
                    delta=float(np.max(abs(prefix-common)));assert delta<1e-9
                    maximum=max(maximum,delta);pairs+=1
                common=prefix;r['layout']=layout;r['connector_rms_cm']=cm_rms(ey[mask]);rows.append(r)
    summary=[]
    for mode,layout in itertools.product(['base','mechanical'],['straight','S']):
        sel=[r for r in rows if r['mode']==mode and r['layout']==layout]
        summary.append(dict(mode=mode,layout=layout,**group(sel),connector_rms_cm=float(np.mean([r['connector_rms_cm'] for r in sel]))))
    csvwrite(home/'逐场.csv',rows);csvwrite(home/'等长连接段对照.csv',summary)
    (home/'verification.json').write_text(json.dumps(dict(pairs=pairs,new_runs=pairs,common_prefix_max=maximum,identical_lengths_and_omega_stations=True),indent=2)+'\n')


if __name__=='__main__':analyze()

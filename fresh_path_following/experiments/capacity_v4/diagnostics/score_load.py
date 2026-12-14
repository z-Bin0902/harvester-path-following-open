from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import *
from holdout_design import *
def run():
    out=[];replay=[]
    for r in ROUTES:
        for s in SEEDS:
            for m in ('joint','gservo'):
                f=path(H,'test',r,s,m);d=load(f);t=d['trace']
                root=H/'runs/conditional'/f'r{r}_shock'/str(s)/m
                assert read(root/'checked.json')['verified']
                for name,t0 in zip(('load','unload'),d['result']['change_s']):
                    j=int(round(float(t0)*5));source=root/(name+'.mat')
                    if len(t)<j+31:continue
                    z=load(source);x=z['Z'];a=t[j:j+31]
                    eq(z['A'][:,cols],a[:,cols]);eq(x[:,37],t[j-1,37]);assert np.all(x[:,37]!=a[:,37])
                    eq(z['Q'][0],d['paramsLog'][j]);eq(x[0,np.setdiff1d(cols,37)],a[0,np.setdiff1d(cols,37)])
                    eq(x[1:,11],x[:-1,15]);close(x[:,17],0)
                    assert np.max(abs(x[:,15]))<=1.05+1e-10 and np.max(abs(x[:,45]))<=.105+1e-10
                    e=a[:,2]*100;y=x[:,2]*100
                    out.append(dict(route=r,seed=s,mode=m,event=name,t0_s=t0,step_rms=rms(e),keep_rms=rms(y),
                        delta_cm=rms(e)-rms(y),step_band=int(np.isfinite(bandwindow(e))),keep_band=int(np.isfinite(bandwindow(y))),
                        peak_step_cm=peak(e),peak_keep_cm=peak(y),diff_rms_cm=rms(e-y),mat=str(source.relative_to(H)),sha256=sha(source)))
    b=save('conditional',out)
    print(save('conditional_groups',b.groupby(['mode','event']).agg(n=('seed','size'),step=('step_rms','mean'),keep=('keep_rms','mean'),
           delta=('delta_cm','mean'),step_ok=('step_band','sum'),keep_ok=('keep_band','sum'),step_peak=('peak_step_cm','max'),
           keep_peak=('peak_keep_cm','max'),diff=('diff_rms_cm','mean')).reset_index()).round(3).to_string(index=False))
    for f in sorted((H/'runs/replication').glob('*/trajectory.mat')):
        m=f.parent.name;src=path(H,'dev',318263,127157,m);a=load(src);b=load(f)
        eq(a['trace'][:,cols],b['trace'][:,cols])
        for k in ('paramsLog','resources','additional','longitudinal','rawNav','noise','fieldLog','audit','reference','gates'):eq(a[k],b[k])
        replay.append(dict(route=318263,seed=127157,mode=m,n=len(a['trace']),mat=str(f.relative_to(H)),sha256=sha(f),outcome_sha256=sha(f.with_name('outcome.json'))))
    assert len(replay)==16
    save('replication',replay)
if __name__=='__main__':run()

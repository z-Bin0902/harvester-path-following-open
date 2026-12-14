"""Post hoc mechanism checks on existing data only."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data7 import *
import witness
from explore import compare
def custom(z,u,prev,mid,old,order):
    if order not in ['shear','track','shear2']:return base(z,u,prev,mid,old,order)
    X=base(z,u,prev,mid,old,'bend')
    if order=='shear':return np.c_[X[:,:9],X[:,14:]]
    if order=='track':return X[:,:14]
    return np.c_[X[:,:9],np.abs(z[:,2,None])*X[:,14:],X[:,14:]]
base=witness.feats
def run():
    witness.feats=custom
    a=tab('actions');rows=[]
    for q in jobs('longrun'):
        d=load(raw(q));t=d['trace'];h=load(raw(q).with_name('actions.mat'));ix=h['ix'].astype(int)-1
        v=a[(a.history==q['mode'])&(a.seed==q['seed'])&(a.route==q['route'])&(a.pattern==q['pattern'])].copy()
        eq(v.tick,np.repeat(ix+1,6))
        v['g']=np.repeat(d['decision'][ix,9],6)
        v['slip']=np.repeat(t[ix,52:54].mean(1)-t[ix,51],6);v['context']=abs(np.tanh(v.slip/.25))
        for m in ['shear','track','shear2']:v[m]=witness.coupled(t,ix,h['plan'],'smooth',m)[0]-v.truth_cm
        for k in [1,2]:
            v['blend'+str(k)]=v.linear_cm+v.context**k*(v.response_cm-v.linear_cm)
        rows.append(v)
    witness.feats=base
    x=pd.concat(rows,ignore_index=True);z=x[x.branch<5].copy();z['gain_cm']=abs(z.linear_cm)-abs(z.response_cm)
    g=z.groupby(['history','stage','target','part'])
    save('mechanism',g.agg(samples=('tick','size'),slip_mean=('slip','mean'),slip_med=('slip','median'),drive_mean=('g','mean'),context=('context','mean'),nonlinear_gain=('gain_cm','mean')).reset_index())
    out=[]
    for k,a in x.groupby('history'):
        b=compare(a,['linear_cm','response_cm','shear','track','shear2','blend1','blend2']);b['history']=k;out.append(b)
    print(save('structure',pd.concat(out)).round(3).to_string(index=False))
if __name__=='__main__':run()

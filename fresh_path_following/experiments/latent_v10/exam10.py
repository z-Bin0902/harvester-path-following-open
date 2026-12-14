"""Independent signal for capability timing. Evaluation-only, never a policy input."""
from state10 import *
import exam9
exam9.H=H
def evaluate_probe(r,g,folder):
    if g!='H':return probe(r,g,folder)
    d=load(H/'runs/examload'/f'{r}.mat');assert d['route']==r
    u=d['u'];nav=d['nav'];close(u,.51*np.sin(.66*d['t'])+.14*np.sin(1.17*d['t']))
    assert max(abs(np.diff(u)))<.105
    j=np.arange(20,len(u)-4);b=j+5;h=nav[j,2]
    y=(nav[b,1]-nav[j,1])*np.cos(h)-(nav[b,0]-nav[j,0])*np.sin(h)
    z=np.c_[nav[:,5],nav[:,4],(nav[:,7]-nav[:,6])/2]
    c=np.tanh((nav[j,6:8].mean(1)-nav[j,3])/.25)
    return u,nav,j,b,y,z,c
exam9.probe=evaluate_probe
def evaluate(q,d):
    t=d['trace'];m=q['mode'];g=q['pattern'][1];idx=switches(q,d)[0]+np.arange(101)
    if m in ('sync','direct'):
        xs,_=exam9.one(q,d)
        return xs[m].to_numpy()
    cmd,nav,j,end,y,z,c=evaluate_probe(q['route'],g,H/'runs/exam');assert len(j)==156
    zp=np.c_[z,nav[:,3],nav[:,6:8].mean(1)]
    hist=bank10(nav[:,6:8],np.c_[2-cmd,2+cmd])
    B,_,_,_=identify(t,idx,m)
    result=[]
    for start in range(0,101,16):
        startids=np.arange(start,min(start+16,101));v0=np.repeat(startids,len(j));jj=np.tile(j,len(startids))
        action=cmd[jj[:,None]+np.arange(5)]
        r=roll(zp[jj],hist[jj],action,cmd[jj-1],np.full(len(jj),2.),B[v0],None,m,mid=np.full_like(action,2.))[0]
        e=100*(lat(r,r[:,:,3]).reshape(-1,len(j))-y)
        result.extend(np.sqrt((e**2).mean(1)))
    return np.asarray(result)
def test(k):
    xs=[];rows=[]
    for q in jobs(k):
        m=q['mode'];p=q['pattern']
        if m not in ('sync','direct','deep','trust','observer','fixed10','reserve','recover'):continue
        if len(p)>3 and m not in ('direct','deep','trust'):continue
        d=load(path(q));v=evaluate(q,d)
        item=dict(key(q),scene=q['scene'],target=p[1],source=k.replace('plus',''))
        xs.extend(dict(item,sec=i/5,rms_cm=val) for i,val in enumerate(v))
        good=v<=5;hit=np.flatnonzero(np.convolve(good[:51],np.ones(6),'valid')==6);step=hit[0]+5 if len(hit) else np.nan
        rows.append(dict(item,confirmed=int(len(hit)>0),steps=step,sec=step/5,pass20=int(good[-1]),at20=v[-1],
             maintained=int(good[30:].all()),mean620=v[30:].mean(),worst=v[30:].max(),n=156))
    save(k+'_bench',xs);x=save(k+'_exam',rows)
    print(k,len(x),x.confirmed.sum(),flush=True)
def totals():
    x=pd.concat([tab(k+'_exam') for k in names])
    y=x.groupby(['source','target','mode']).agg(n=('seed','size'),confirmed=('confirmed','sum'),sec=('sec','median'),steps=('steps','median'),pass20=('pass20','sum'),at20=('at20','mean'),stable=('maintained','sum'),mean620=('mean620','mean'),worst=('worst','mean')).reset_index()
    save('exam_groups',y)
names=['retest','hardtest','short','plusshort','load','plusload','long','mirror','confirm','pluslong','plusmirror']
if __name__=='__main__':
    for k in sys.argv[1:] or names:test(k)
    if all((S/(k+'_exam.csv')).exists() for k in names):totals()

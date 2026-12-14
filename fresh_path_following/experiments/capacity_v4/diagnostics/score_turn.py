"""Post-hoc same-state tests on every subsequent turn, without selecting failures."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import *
from holdout_design import ROUTES,SEEDS
def score():
    rows=[];modes=['early','gate','live']
    for r in ROUTES:
        for s in SEEDS:
            base=path(H,'test',r,s,'gservo');src=load(base);t=src['trace'];par=src['paramsLog']
            folder=H/'runs/isolate'/f'r{r}_shock'/str(s)
            assert read(folder/'checked.json')['verified']
            for turn in range(2,7):
                g=src['gates'][turn-1];i=max(301,np.flatnonzero(t[:,1]>=g[0]-6.4)[0])
                assert t[i,1]<g[0]
                for m in modes:
                    f=folder/f'turn{turn}_{m}.mat';d=load(f);x=d['Z'];p=d['Q']
                    assert d['tick']==i+1;eq(d['g'],g)
                    eq(x[0,:12],t[i,:12]);eq(x[1:,11],x[:-1,15]);close(x[:,17],0)
                    assert np.max(abs(x[:,15]))<=1.05+1e-9 and np.max(abs(x[:,45]))<=.105+1e-9
                    eq(p[:,18:34],np.broadcast_to(par[i-1,18:34],(len(p),16)))
                    if m!='live':eq(p[:,:18],np.broadcast_to(par[300 if m=='early' else i-1,:18],(len(p),18)))
                    else:eq(x[:,27],x[:,26]//10)
                    e=x[:,2]*100;pos=x[:,1];arc=e[(pos>=g[1])&(pos<g[2])];whole=e[(pos>=g[0])&(pos<g[3])];ex=e[pos>=g[3]][:31]
                    hit=int(np.isfinite(bandwindow(ex)));assert len(ex)==31
                    rows.append(dict(route=r,seed=s,turn=turn,mode=m,start_s=t[i,0],steps=i,arc_cm=rms(arc),peak_cm=peak(whole),
                        retained=hit,joint=int(hit and rms(arc)<=11.5),sat=sum(abs(x[:,15])>=1.05-1e-8),
                        mat=str(f.relative_to(H)),sha256=sha(f)))
    a=save('isolated_turns',rows);assert len(a)==360
    agg=dict(n=('route','size'),arc_cm=('arc_cm','mean'),median=('arc_cm','median'),peak_cm=('peak_cm','max'),joint=('joint','sum'),retained=('retained','sum'))
    base=a.groupby(['mode','turn']).agg(**agg).reset_index()
    save('isolated_groups',base)
    print(base.round(2).to_string(index=False))
    data=[]
    for label,q in [('all',a),('947243_3',a[(a.route==947243)&(a.turn==3)]),('others',a[(a.route!=947243)|(a.turn!=3)])]:
        b=q.pivot(index=['route','seed','turn'],columns='mode',values='arc_cm')
        for m in modes:
            u=q[q['mode']==m]
            data.append(dict(set=label,mode=m,n=len(u),arc_cm=u.arc_cm.mean(),median=u.arc_cm.median(),peak_cm=u.peak_cm.max(),
                       retained=u.retained.sum(),joint=u.joint.sum(),better_than_early=sum(b[m]<b.early),better_than_gate=sum(b[m]<b.gate)))
    print(save('isolated_summary',data).round(3).to_string(index=False))
if __name__=='__main__':score()

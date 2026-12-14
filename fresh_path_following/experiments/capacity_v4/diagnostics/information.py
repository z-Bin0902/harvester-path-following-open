"""Post-hoc predict-then-observe comparison before the *same-state* split.
Only already completed, post-60 s transitions are eligible. No threshold tuning.
"""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from common import *
def run():
    x=tab('isolated_turns');rows=[]
    for (r,s),a in x.groupby(['route','seed']):
        d=load(path(H,'test',r,s,'gservo'));t=d['trace'];p=d['paramsLog']
        z=np.c_[t[:,47],t[:,46],(t[:,53]-t[:,52])/2]
        phi=np.c_[z[:-1],t[:-1,15],t[:-1,11],np.ones(len(t)-1)]
        delta=np.diff(z,axis=0);live=p[:-1,:18].reshape(-1,3,6)
        err=lambda u:np.mean(((delta-u)/[.35,.45,1.05])**2,axis=1)
        early=err(phi@p[300,:18].reshape(3,6).T)
        recent=err(np.einsum('ijk,ik->ij',live,phi))
        for j,q in a.groupby('turn'):
            q=q.set_index('mode');i=int(q.loc['live','steps']);last=i-1
            for w in (10,30):
                if last-w<300:continue
                win=slice(last-w,last)
                a0=early[win].mean();a1=recent[win].mean()
                choice='live' if a1<a0 else 'early'
                rows.append(dict(route=r,seed=s,turn=j,at_s=t[i,0],window_s=w/5,loss_early=a0,loss_live=a1,choice=choice,
                    std_cmd=t[win,15].std(),mean_k=np.mean(abs(t[win,55])),improved=int(q.at['live','arc_cm']<q.at['early','arc_cm']),
                    chosen_arc=q.at[choice,'arc_cm'],chosen_ok=q.at[choice,'joint'],live_arc=q.at['live','arc_cm'],early_arc=q.at['early','arc_cm'],
                    early_ok=q.at['early','joint'],live_ok=q.at['live','joint']))
    a=save('available_evidence',rows)
    groups=[]
    for w,b in a.groupby('window_s'):
        take=(b.choice=='live')
        groups.append(dict(window_s=w,eligible=len(b),prefer_live=take.sum(),helped=b.improved.sum(),true_positive=(take&b.improved.eq(1)).sum(),
                           joint=b.chosen_ok.sum(),act_live=b.live_ok.sum(),act_early=b.early_ok.sum(),mean_arc=b.chosen_arc.mean(),
                           live=b.live_arc.mean(),early=b.early_arc.mean()))
    print(save('evidence_groups',groups).round(4).to_string(index=False))
    print(a[(a.route==947243)&(a.turn==3)].round(6).to_string(index=False))
if __name__=='__main__':run()

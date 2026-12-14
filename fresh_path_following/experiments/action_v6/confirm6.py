"""Validation of causal, shadow-only forecasts, sealed after the earlier analysis."""
from risk6 import *
from matrix import A,NEW
from transfer.lock import lock
from results import study
def check_transfer():
    lock()
    rows=[];proof=[];rec=[]
    for q in jobs('transfer'):
        d=load(raw(q));f=H/'runs/confirmation'/q['scene']/str(q['seed'])/q['mode']/'actions.mat'
        pred=predict(d,f)
        x=evaluate(d,q,f);x['history']=q['mode']
        for m,v in pred.items():x[m]=v
        x['online_cm']=x.online-x.truth_cm;close(x.weight,x.both_weight)
        x=features(x);rows.append(x)
        rec.append(dict(key(q),mat=str(f.relative_to(H)),sha256=sha(f),states=len(x)//6))
        r=rank(x);r['history']=q['mode'];proof.append(r)
    x=pd.concat(rows,ignore_index=True);y=pd.concat(proof,ignore_index=True)
    assert len(x)==6*x.groupby(['mat','tick']).ngroups
    save('confirmation_trials',rec)
    save('confirmation_action',x[['history','route','seed','pattern','tick','stage','target','part','branch','action','mass','weight','expected','transport','truth_cm','all_cm','none_cm','both_cm','projected_cm','benefit_cm']])
    cols=['history','stage','target','score']
    for keys,name in [(cols,'rank'),(cols+['route','seed','pattern'],'by_run'),(cols+['part'],'by_part')]:
        f=y.groupby(keys).agg(nstates=('tick','size'),split=('pairs','sum'),hit=('hits','sum'),n=('n','sum'),overall_hit=('all_hits','sum')).reset_index()
        f['conditional']=f.hit/f.split;f['all']=f.overall_hit/f.n
        if name=='rank':print(f[f.score.isin(['weight','transport'])].round(3).to_string(index=False))
        save('confirmation_'+name,f)
    z=x[x.branch<5]
    comp=[];i,j=np.triu_indices(5,1)
    for k,g in z.groupby(['history','stage','target']):
        b=g.benefit_cm.to_numpy().reshape(-1,5)
        for m in ['transport','weight','mixscore']:
            u=g[m].to_numpy().reshape(-1,5);gap=u[:,i]-u[:,j];split=(b[:,i]*b[:,j]<0)
            large=split&(abs(b[:,i])>=1)&(abs(b[:,j])>=1);match=.5+.5*np.sign(gap*(b[:,i]-b[:,j]));match[abs(gap)<1e-10]=.5
            comp.append(dict(history=k[0],stage=k[1],target=k[2],mode=m,n=large.sum(),hit=match[large].sum(),rate=match[large].mean(),total=b.size,beneficial=(b>0).sum(),correct=((b>0)==(u>(.5 if m=='weight' else 0))).sum()))
    save('confirmation_margin',comp)
    h=['history','stage','target']
    for v,name in [(['action'],'err'),(['part','action'],'part')]:
        w=x.groupby(h+v);a=w[['none_cm','all_cm','both_cm','projected_cm','online_cm']].agg(rms)
        a['n']=w.size();a['mass']=w.mass.median();save('confirmation_'+name,a.reset_index())
    print(len(x)//6,'states',len(x),'branches')
if __name__=='__main__':
    study('transfer');check_transfer()

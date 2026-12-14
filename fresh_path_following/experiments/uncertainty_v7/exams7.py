"""Factor the independent exam into history and retrieval effects. Offline only."""
from data7 import *
def score(cohort):
    out=[]
    sec=np.array([0,2,4,6,10,20])
    for q in jobs(cohort):
        if q['pattern'] not in ['ABA','BAB']:continue
        d=load(raw(q));t=d['trace'];i=switches(q,d)[0]+sec*5
        R=d['memoryLog'][i];W=R[:,:54].reshape(-1,3,3,6).transpose(0,1,3,2);L,D,C=W[:,0],W[:,1],W[:,2]
        test=probe(q['route'],q['pattern'][1],H/'runs/exam')
        Q=L[:,None]+(test[-1][None,:,None,None]-R[:,54,None,None,None])*C[:,None]
        table={m:exam(test,w)[:,0] for m,w in [('current',L+D),('bank',L),('retarget',Q),('retarget_fast',Q+D[:,None])]}
        for j,s in enumerate(sec):
            a=dict(key(q),target=q['pattern'][1],sec=s,history=R[j,54],exam_context=np.mean(test[-1]))
            for m,z in table.items():a[m]=z[j];a['pass_'+m]=int(z[j]<=5)
            out.append(a)
    x=save(cohort+'_readout',out);r=tab(cohort+'_curve')
    w=x.merge(r.query("event=='new' and steps in [0,10,20,30,50,100]"),on=['route','seed','pattern','mode','sec'],validate='1:1')
    close(w.current,w.dy_cm,tol=1e-6);assert len(w)==len(x)
    c=x.groupby(['mode','target','sec']);v=c[['current','bank','retarget','retarget_fast','history','exam_context']].mean()
    v['n']=c.size()
    for col in v.columns[:4]:v['pass_'+col]=c['pass_'+col].sum()
    print(save(cohort+'_readout_groups',v.reset_index()).query("sec==20 and mode in ['joint','rate','rateSlip']").round(2).to_string(index=False))
if __name__=='__main__':
    for k in (sys.argv[1:] or ['test','extra']):score(k)

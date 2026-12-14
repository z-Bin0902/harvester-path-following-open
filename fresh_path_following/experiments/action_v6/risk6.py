"""Extra shadow experiment. Past five-step forecast errors as online evidence."""
from data6 import *
from query6 import queries
from predict6 import evaluate
from scipy.spatial.distance import cdist

def measured(d,ix,u):
    t=d['trace'];C=d['memoryLog'][ix,:36].reshape(-1,2,3,6);old=t[ix,11]
    y=t[ix,47];belt=(t[ix,53]-t[ix,52])/2;lat=t[ix,46];v=t[ix,51];c=d['memoryLog'][ix,54]
    vals=[]
    for m in [C[:,0],C.sum(1)]:
        Z=np.c_[y,lat,belt];h=np.zeros(len(ix));delta=h.copy();prev=old
        for j in range(5):
            nxt=Z+(m@np.c_[Z,u[:,j],prev,np.ones(len(ix))][:,:,None]).squeeze(-1)
            h1=h+.1*(Z[:,0]+nxt[:,0]);delta+=.1*(v*(np.sin(h)+np.sin(h1))+Z[:,1]*np.cos(h)+nxt[:,1]*np.cos(h1))
            h=h1;Z=nxt;prev=u[:,j]
        vals.append(delta*100)
    gap=t[ix-1,42:44].mean(1)-v
    features=np.c_[y/.105,belt/.21,c/.25,old/.21,(u[:,-1]-old)/.21,(u.mean(1)-old)/.105,v/.25,gap/.25]
    return features,vals[0],vals[1]-vals[0]
def predict(d,file):
    h=load(file);t=d['trace'];start=h['ix'].astype(int)-1;ix=np.repeat(start,6)
    u=h['plan'].reshape(-1,5)
    feat,yl,D=measured(d,ix,u)
    info=queries(d,ix,u);w=info['both'].mean(1)
    # Load completed *observed* five-step trajectories from this cold start only.
    past=np.arange(21,start[-1]-4);end=past+5
    F,L,delta=measured(d,past,t[past[:,None]+np.arange(5),15]);psi=t[past,50]
    Z=100*((t[end,49]-t[past,49])*np.cos(psi)-(t[end,48]-t[past,48])*np.sin(psi))
    residual=Z-L
    result=dict(weight=w,impact=(2*w-1)*D**2)
    # Ridge in cm^2. 1 cm of unresolved correction gets a single prior vote.
    for name in ['memory','transport','risk','strength','prior','online','mass','expected']:
        result[name]=np.zeros(len(ix))
    for f in range(0,len(ix),192):
        r=slice(f,f+192);n=np.searchsorted(end,ix[r].max(),side='right')
        age=ix[r,None]-end[None,:n]
        dist=cdist(feat[r],F[:n],metric='sqeuclidean')
        K=np.exp(-.5*dist)*np.where(age>=0,1.,0.)
        a=delta[:n];b=residual[:n];a2=K@(a*a);ab=K@(a*b)
        # Each older window is admitted only after all 5 observations arrived.
        gate=np.clip((ab+w[r])/(1+a2),0,1)
        result['memory'][r]=gate
        result['risk'][r]=D[r]**2*(2*gate-1)
        result['strength'][r]=a2
        # Alternative: predict the actual signed residual and compare both endpoints.
        expected=(K@b+w[r]*D[r])/(K.sum(1)+1)
        result['mass'][r]=K.sum(1);result['expected'][r]=expected
        result['transport'][r]=2*D[r]*expected-D[r]**2
        prior=(K@(2*a*b-a*a)+(2*w[r]-1)*D[r]**2)/(K.sum(1)+1)
        result['prior'][r]=prior
        result['online'][r]=yl[r]+gate*D[r]
    return result
def features(x):
    d=x.all_cm-x.none_cm
    x['projected_cm']=x.none_cm+np.clip(x.expected,np.minimum(d,0),np.maximum(d,0))
    # K is an effective count in samples. One second of windows overlap.
    x['mixscore']=((2*x.weight-1)+x.mass/5*x.transport/(d**2+1))/(1+x.mass/5)
    return x
def rank(x):
    h=x[x.branch<5];base=h.iloc[::5];i,j=np.triu_indices(5,1);b=h.benefit_cm.to_numpy().reshape(-1,5)
    pairs=b[:,i]*b[:,j]<0;gap=b[:,i]-b[:,j];out=[]
    for m in ['weight','impact','memory','risk','transport','prior','mixscore']:
        a=h[m].to_numpy().reshape(-1,5);v=a[:,i]-a[:,j]
        score=.5+.5*np.sign(v*gap);score[abs(v)<1e-10]=.5
        row=base[['route','seed','pattern','stage','target','part','tick']].copy()
        row['score']=m;row['pairs']=pairs.sum(1);row['hits']=(score*pairs).sum(1)
        row['all_hits']=score.sum(1);row['n']=10
        out.append(row)
    return pd.concat(out)
def summarize(x,prefix):
    result=rank(x)
    f=lambda cols:result.groupby(cols).agg(pairs=('pairs','sum'),hits=('hits','sum'),all_hits=('all_hits','sum'),n=('n','sum')).reset_index()
    m=f(['stage','target','score']);m['accuracy']=m.hits/m.pairs;m['overall']=m.all_hits/m.n
    print(m.pivot(index=['stage','target'],columns='score',values='accuracy').round(3))
    print(x[x.branch==5].groupby(['stage','target'])[['none_cm','all_cm','both_cm','projected_cm','online_cm']].agg(rms).round(2))
    if prefix:
        save(prefix+'_rank',m);save(prefix+'_by_run',f(['stage','target','score','route','seed','pattern']))
        save(prefix+'_predictions',x)
        save(prefix+'_rmse',x.groupby(['stage','target','action'])[['none_cm','all_cm','both_cm','projected_cm','online_cm']].agg(rms).reset_index())
def run(cohort,prefix=None):
    rows=[]
    for q in jobs(cohort):
        if q['mode']!='adaptive':continue
        d=load(raw(q));file=H/('runs/probe' if cohort=='longrun' else 'runs/confirmation')/q['scene']/str(q['seed'])/'actions.mat'
        result=predict(d,file)
        # Truth for simulated branches is opened solely for scoring.
        x=evaluate(d,q,file)
        for m,v in result.items():x[m]=v
        x['online_cm']=x.online-x.truth_cm
        close(x.weight,x.both_weight)
        rows.append(features(x))
    summarize(pd.concat(rows,ignore_index=True),prefix)
if __name__=='__main__':run('longrun','explore')

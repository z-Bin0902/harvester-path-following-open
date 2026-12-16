from run import *
# Only previously seen development conditions. Scoring across paths is paired within a baseline.
def options():
    rng=np.random.RandomState(9831)
    yield 'wheel','pursuit',[[a,a/1.2,.255,0,0,0] for a in [2.4,3.06,4.2,5.4,6.6,8]]
    yield 'track','pursuit',[[a,a/1.2,b,0,0,0] for a in [1.75,2.4,3.06,4.2,5.4,6.6] for b in [.65,.85,1.1]]
    yield 'track','valvepd',[[.30,.76,.20,.02,.85,0]]+[[r.uniform(.05,.5),r.uniform(.2,1.25),r.uniform(.02,.38),r.uniform(.005,.09),r.uniform(.56,1.20),0] for r in [rng]*27]
    yield 'track','twist',[[r.uniform(.1,.68),r.uniform(.08,.84),r.uniform(.005,.2),r.uniform(.0002,.02),r.uniform(.04,.23),r.uniform(.55,1.18)] for r in [rng]*32]
def tune(job):
    params,mode,d=job
    scores=[]
    for k,q in enumerate(d):
        task=dict(q,mode=mode,params=params,batch='tune',id=q['id'])
        one(task)
        z=np.loadtxt(file(task),delimiter=',',skiprows=1,usecols=(2,-1))
        scores.append((0 if z[-1,1]==1 else 4)+np.sqrt(np.mean(z[:,0]**2)))
    return np.mean(scores)
if __name__=='__main__':
    gains={};rows=[];i=0
    for kind,m,opts in options():
        group=[r for r in manifest('dev')+manifest('pilot') if r['kind']==kind and r['mode']==m]
        jobs=[]
        for par in opts:
            jobs.append((par,m,[dict(q,id=i+j) for j,q in enumerate(group)]))
            i+=len(group)
        with ThreadPoolExecutor(max_workers=6) as pool:loss=list(pool.map(tune,jobs))
        gains[kind+'_'+m]=opts[int(np.argmin(loss))]
        for p,x in zip(opts,loss):rows.append([kind,m,*p,x,len(group)])
        print(kind,m,len(group),gains[kind+'_'+m],min(loss),flush=True)
    pd.DataFrame(rows,columns=['kind','mode','a1','a2','a3','a4','a5','a6','loss','n']).to_csv(H/'summary/tuning.csv',index=False)
    (H/'gains.json').write_text(json.dumps(gains,indent=2)+'\n')

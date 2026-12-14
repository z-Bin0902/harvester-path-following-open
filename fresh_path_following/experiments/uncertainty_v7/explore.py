from witness import *
from risk6 import measured
def compare(df,names):
    rows=[];i,j=np.triu_indices(5,1)
    for k,x in df.groupby(['stage','target']):
        grid=x[x.branch<5]
        y=grid.benefit_cm.to_numpy().reshape(-1,5);opp=y[:,i]*y[:,j]<0
        for n in names:
            a=x.all_cm-x.none_cm;S=2*a*(x[n]-x.none_cm)-a*a
            p=S[x.branch<5].to_numpy().reshape(-1,5)
            choices=(p[:,i]-p[:,j])*(y[:,i]-y[:,j]);pair=np.mean((choices>0)[opp])
            val=x.none_cm+np.clip(x[n]-x.none_cm,np.minimum(0,a),np.maximum(0,a))
            rows.append(dict(stage=k[0],target=k[1],name=n,rmse=rms(x[n]),mix=rms(val),pair=pair,harm=(p[y<0]<0).mean(),help=(p[y>0]>0).mean(),hit=((p>0)==(y>0)).mean()))
    return pd.DataFrame(rows)
def run(specs,num=4):
    x=pd.read_csv(V6/'summary/confirmation_action.csv');x=x[x.history=='bothFree_reserve']
    rows=[]
    for a,q in enumerate([j for j in read(V6/'transfer.json') if j['mode']=='bothFree_reserve' and j['seed']==683213][:num]):
        d=load(raw(q,V6));t=d['trace']
        f=load(V6/'runs/confirmation'/q['scene']/str(q['seed'])/q['mode']/'actions.mat')
        part=x[(x.route==q['route'])&(x.seed==q['seed'])&(x.pattern==q['pattern'])].copy()
        ix=f['ix'].astype(int)-1;eq(part.tick,np.repeat(ix+1,6));part['baseline']=part.expected+part.none_cm
        for name,spec in specs.items():part[name]=model(t,ix,f['plan'],*spec)[0]-part.truth_cm
        rows.append(part)
    a=compare(pd.concat(rows),['baseline',*specs])
    print(a.round(3).to_string(index=False))
if __name__=='__main__':
    specs={n:(n,'linear',w) for n,w in [('none',1),('drive',.03),('lag',.03),('bias',.03),('smooth',.03),('diff',.06),('slip',.08),('pair',1)]}
    specs.update({w:('smooth',w,.03) for w in ['lateral','drive','bend','quad']})
    run(specs)

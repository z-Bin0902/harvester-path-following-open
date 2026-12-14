"""Cross the predicted speed, nominal response and action sensitivities on shared prefixes."""
from data9 import *
def study(part=False):
    cases=[];files=[];cols=np.r_[0:35,37:61]
    for q in jobs('mirror')+jobs('long'):
        if q['mode']!='sync':continue
        p=H/'runs/split'/q['scene']/str(q['seed'])/'split.mat'
        if part and not p.exists():continue
        d=load(path(q));t=d['trace'];f=load(p);prev=load(H/'runs/exits'/q['scene']/str(q['seed'])/'exits.mat')
        tag=dict(key(q),scene=q['scene']);del tag['mode']
        eq(f['starts'][1:],prev['starts']);eq(f['startsX'][:,1:],prev['startsX'])
        files.append(dict(tag,mat=str(p.relative_to(H)),sha256=sha(p)))
        for j in range(3):
            i0=f['starts'][j]-1;n=101 if not j else 90
            if not j:assert i0==switches(q,d)[0]
            base=t[i0:i0+n]
            for i,m in enumerate(f['labels']):
                z=f['Z'][:n,:,i,j];eq(z[0,:12],base[0,:12]);assert np.isfinite(z[:,2]).all()
                if i==0:eq(z[:,cols],base[:,cols])
                if j and i<3:eq(z[:,cols],prev['Z'][:,:,[0,3,5][i],j-1][:,cols])
                close((z[:,43]-z[:,42])/2,z[:,15]);close(z[:,17],0.)
                assert max(abs(z[:,45]))<=.105+1e-9 and max(abs(z[:,15]))<=1.05+1e-9
                if j:
                    a=f['gates'][int(f['turn'])-2+j];mask=(z[:,1]>=a[2])&(z[:,1]<a[3])
                    assert mask.sum()>10 and z[-1,1]>a[3]
                    y=z[mask,2]*100;u=z[z[:,1]<a[2],2]*100
                else:
                    y=z[30:,2]*100;u=z[:31,2]*100
                cases.append(dict(tag,stage=['early','first','second'][j],side='right' if q['mirror']!=(j==2) else 'left',target='B' if j else q['pattern'][1],
                       arm=m,start=i0+1,cm=rms(y),peak=peak(y),early=rms(u),within=int(peak(y)<=5+1e-11),ms=z[:,61].mean()))
    if not cases:return
    x=pd.DataFrame(cases);x['delta']=x.cm-x.groupby(['scene','seed','stage']).cm.transform('first')
    def group(extra):
        g=x.groupby(['cohort','stage','side','target','arm']+extra)
        return g.agg(n=('seed','size'),mean_cm=('cm','mean'),peak=('peak','mean'),early=('early','mean'),within=('within','sum'),
           delta=('delta','mean'),median=('delta','median'),down=('delta',lambda z:sum(z<-1e-8)),ms=('ms','mean')).reset_index()
    a=group([])
    if not part:
        assert len(cases)==1152 and len(files)==48
        save('split_files',files);save('split',x);save('split_groups',a);save('split_routes',group(['route']));save('split_seeds',group(['seed']))
    print(len(files),len(cases))
    print(a.pivot(index='arm',columns=['cohort','stage','target'],values='mean_cm').round(4).to_string())
    print(a[a.stage=='early'].pivot(index='arm',columns=['cohort','target'],values=['within','early']).round(3).to_string())
if __name__=='__main__':study('--part' in sys.argv)

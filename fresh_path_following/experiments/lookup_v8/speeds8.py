from predict8 import *
def speedtest():
    allrows=[];records=[]
    for q in jobs('long')+jobs('mirror'):
        if q['mode']!='local':continue
        f=raw(dict(q,cohort='speed')).parent.parent/'speed.mat'
        y=load(f); records.append(dict(key(q),mat=str(f.relative_to(H)),sha256=sha(f)))
        d=load(raw(q));t=d['trace'];idx=y['ix'].astype(int)-1
        z,_,_,prev,pr=series(t);fit,inv=identify14(t,idx)
        w,_,_,h=rollout(z[idx],y['u'],pr[idx],prev[idx],fit,inv,mid=y['common'])
        forecast=.5*(w[:,:-1,3]+w[:,1:,3]);close(forecast[:,:4],y['model'][:,:4],1e-7)
        close(y['common'],d['lookup8'][idx,5:10]);close(y['u'],d['stage1'][idx,48:53])
        baseline=y['original'];blend=baseline+(forecast-baseline)/(1+h)
        k0=18+2*(q['pattern'][0]=='B');s=t[idx,1]
        for j,k in enumerate([2,k0,k0+1]):
            a,b,c,e=d['gates'][k];side='left' if k%2==int(q['mirror']) else 'right'
            for name,l,r in [('entry',a,b),('arc',b,c),('out',c,e)]:
                select=(s>=l)&(s<r)
                data=dict(key(q),stage=['new_'+q['pattern'][1],'first','second'][j],side=side,part=name,n=sum(select))
                for label,v in [('prior',baseline),('coupled',forecast),('blend',blend)]:
                    error=(v-y['actual'])[select];progress=20*error.sum(1)
                    data.update({label+'_rms':rms(error),label+'_cm':rms(progress),label+'_bias_cm':progress.mean()})
                allrows.append(data)
    x=save('velocity',allrows);save('velocity_records',records)
    g=x.groupby(['cohort','stage','side','part']);a=g.mean(numeric_only=True).drop(columns=['seed','route','n']);a['trips']=g.size();a['starts']=g.n.sum()
    print(save('velocity_groups',a.reset_index()).query("part=='out'")[['cohort','stage','side','trips','prior_rms','coupled_rms','prior_cm','coupled_cm','blend_cm']].round(3).to_string(index=False))
if __name__=='__main__':speedtest()

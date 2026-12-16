from common import *
def score():
    bs=[];rows=[]
    for q in read(H/'fork.json'):
        f=file(q);ff=H/'runs/intervention'/f.relative_to(H/'runs')
        d=mat(f);v=mat(ff);t=d['trace'];u=v['trace'];i=int(v['forkPoint'])-1;end=d['gates'][2,3];s0=switch(q,d)[0]
        assert v['result']['complete'] and d['result']['complete']
        assert t[i-1,1]<end-5.5<=t[i,1] and s0==switch(q,v)[0]
        close(t[:i,np.r_[0:35,37:61]],u[:i,np.r_[0:35,37:61]])
        for k in ('rawNav','truthForce','paramsLog','noise'):close(d[k][:i+1],v[k][:i+1])
        close(t[i,15],u[i,15]);mid=u[:,42:44].mean(1);assert np.diff(mid[i-1:i+5]).max()<=1e-9
        assert np.abs(np.diff(mid)).max()<=.090001 and np.abs(u[:,45]).max()<=.1050001
        row=dict(key(q),raw=str(ff.relative_to(H)),sha=sha(ff),fork_s=t[i,0],same_points=i+1,
            changed=sum(abs(t[i:i+5,42:44].mean(1)-mid[i:i+5])>1e-9))
        for a,m in [(t,'normal'),(u,'hold')]:
            seg=(a[:,1]>=d['gates'][2,2])&(a[:,1]<end)
            ix=s0+30+abs(a[s0+30:s0+101,2]).argmax();ep=a[ix,2]*100
            row.update({m+'_'+k:v0 for k,v0 in dict(steady_cm=rms(100*a[s0+30:s0+101,2]),peak_cm=ep,
                stable=int(abs(ep)<=5+1e-11),where_m=a[ix,1]-end,when_s=(ix-s0)/5,v=a[ix,40],dv=a[ix,40]-a[ix-8,40],
                slew=sum(abs(a[ix-14:ix,45])>.104999),out_cm=rms(100*a[seg,2]),out_peak_cm=peak(100*a[seg,2]),
                duration=a[-1,0],at1=a[i+5,40],avg_cmd=a[i:i+5,42:44].mean()).items()})
        bs.append(row)
    x=save('intervention',bs)
    for co,t in x.groupby('cohort'):
        for sel,group in [('all',t),('failed',t[t.normal_stable==0]),('passed',t[t.normal_stable==1])]:
            if len(group)==0:continue
            r=dict(cohort=co,subset=sel,n=len(group),affected=sum(group.changed>0),better=sum(group.normal_out_cm>group.hold_out_cm+1e-9))
            for m in ['normal','hold']:
                r[m+'_stable']=group[m+'_stable'].sum()
                for k in ['steady_cm','out_cm','out_peak_cm','dv','at1','duration']:r[m+'_'+k]=group[m+'_'+k].mean()
            rows.append(r)
    print(save('fork_groups',rows)[['cohort','subset','n','affected','better','normal_stable','hold_stable','normal_out_cm','hold_out_cm','normal_at1','hold_at1']].round(3).to_string(index=False))
if __name__=='__main__':score()

"""Ex post replay of the chosen half-difference, isolating the proposal / applied-action distinction."""
from data7 import *
from assess import combine,measured,queries,coupled,reduced
def beyond(k):
    out=[]
    for q in jobs(k):
        d=load(raw(q));t=d['trace'];v=d['rawNav'];s=t[:,1]
        id0=18+2*int(q['pattern'][0]=='B')
        for j,side in enumerate(['first','second']):
            g=d['gates'][id0+j];a=np.flatnonzero((s>=g[2]-6.4)&(s<g[3]))
            assert a[-1]+5<len(t)
            b=a+5;psi=v[a,2]
            y=100*((v[b,1]-v[a,1])*np.cos(psi)-(v[b,0]-v[a,0])*np.sin(psi))
            u=t[a[:,None]+np.arange(5),15]
            prop=d['supportLog'][a,16:21]
            _,L,D=measured(d,a,u);S1=L+D
            Q=queries(d,a,u)['both']
            judge=coupled if q['mode']!='rateSlip' else reduced
            est,_,_,_,lev=judge(t,a,u[:,None,:])
            p=np.clip((est-L)*D/(D**2+np.finfo(float).eps*1e4),0,1)
            w=Q+(D**2/(D**2+1+lev))[:,None]*(p[:,None]-Q)
            actual=d['supportLog'][a,:5];err=combine(d,a,u,actual)-y
            rho=combine(d,a,u,Q)-y;alt=combine(d,a,u,w)-y
            for part,idx in [('before',s[a]<g[2]),('out',s[a]>=g[2])]:
                ii=a[idx]
                out.append(dict(key(q),side=side,turn=id0+1+j,part=part,n=len(ii),slip=np.mean(t[ii,52:54].mean(1)-t[ii,51]),
                   saturated=sum(abs(t[ii,15])>=1.05-1e-8),slew=sum(abs(t[ii,45])>=.105-1e-8),mismatch=np.abs(prop[idx]-u[idx]).mean(),
                   distance_plan=np.abs(d['supportLog'][ii,48:53]-prop[idx]).mean(),change_mid=np.abs(t[ii[:,None]+np.arange(5),42:44].mean(2)-t[ii-1,42:44].mean(1)[:,None]).mean(),
                   L=rms((L-y)[idx]),S=rms((S1-y)[idx]),R=rms((est-y)[idx]),effect=abs(D[idx]).mean(),direct=(abs(L-y)>abs(S1-y))[idx].mean(),
                   applied_gate=actual[idx].mean(),rescore_gate=w[idx].mean(),initial_gate=Q[idx].mean(),deployed=rms(err[idx]),base=rms(rho[idx]),rescore=rms(alt[idx]),ey=rms(100*t[ii,2])))
    z=save(k+'_flow',out)
    f=z.groupby(['mode','side','part'])
    a=f.mean(numeric_only=True).drop(columns=['route','seed','turn']);a['count']=f.size();a['ticks']=f.n.sum()
    print(save(k+'_flow_groups',a.reset_index()).query("part=='out'")[['mode','side','ticks','slip','slew','mismatch','change_mid','L','S','R','effect','direct','applied_gate','rescore_gate','deployed','base','rescore','ey']].round(3).to_string(index=False))
if __name__=='__main__':
    for k in (sys.argv[1:] or ['longrun','repeat']):beyond(k)

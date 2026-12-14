"""Score only the complete manifests. Each duration is measured in simulation seconds."""
from data9 import *
from common9 import one_trip
from retention import score_one
def study(k):
    files=[];cases=[];turns=[];events=[];series9=[];over=[];visits=[];replay=[];mem=[];prev=None
    for q in jobs(k):
        f=path(q);d=load(f);o=read(f.with_name('outcome.json'));m=q['mode'];p=q['pattern']
        t=d['trace'];n=len(t);group=q['scene'],q['seed']
        if group!=prev:ref=d;prev=group
        try:case,ts,es,ii=one_trip(q,d,o,ref)
        except Exception:print(f);raise
        tag=dict(key(q),scene=q['scene'],side='R' if q['mirror'] else 'L',target='mix' if p=='mix' else p[1])
        origin=tag.copy()
        if k=='dev' and m=='sync':
            old=src(dict(q,cohort=q['archive']));data=load(old);cols=np.r_[0:35,37:61]
            eq(t[:,cols],data['trace'][:,cols])
            for name in ['stage1','supportLog','memoryLog','trackSpeed','lookup8','rawNav']:eq(d[name],data[name])
            replay.append(dict(tag,old='../lookup_v8/'+str(old.relative_to(B)),sha=sha(old),ticks=n))
        files.append(dict(tag,mat=str(f.relative_to(H)),sha=sha(f),outcome=sha(f.with_name('outcome.json')),checked=d['checked9'],ticks=n))
        for row in np.flatnonzero(t[:,61]>200):over.append(dict(tag,row=row+1,ms=t[row,61]))
        for x in ts:x['scene']=q['scene']
        for x in es:x['scene']=q['scene'];x['side']=tag['side']
        turns.extend(ts);events.extend(es)
        case.update(tag);case.update(rms620=np.nan,stable=0,peak620=np.nan)
        if ii[0]+100<n:
            w=t[ii[0]:ii[0]+101];e=100*w[:,2];v=w[:,40]
            fail=np.flatnonzero(abs(e)>5+1e-11);latest=fail[-1]+1 if len(fail) else 0
            a=t[ii[0]:];dist=a[:,1]-a[0,1];post=e[30:];du=w[20:41,45]
            case.update(rms620=rms(post),peak620=peak(post),stable=int(peak(post)<=5+1e-11),outside620=sum(abs(post)>5+1e-11),
               speed620=np.mean(v[30:]),rms1420=rms(e[70:]),rms48=rms(e[20:41]),slew48=sum(abs(du)>.10499999),
               rms10m30=rms(np.interp(np.arange(100,301)/10,dist,a[:,2]*100)) if dist[-1]>=30 else np.nan,
               ready=(latest+5)/5 if latest<=95 else np.nan,ready_steps=latest+5 if latest<=95 else np.nan,
               worst=(30+abs(post).argmax())/5,steps=int(n-1),eqdist20=dist[100])
            for j in range(101):
                series9.append(dict(tag,sec=j/5,ey_cm=e[j],station=dist[j],x=w[j,4],y=w[j,5],yaw=w[j,41],v=v[j],left=w[j,52],right=w[j,53],mid=w[j,42:44].mean(),cmd=w[j,15],du=w[j,45],ref=d['additional'][ii[0]+j,1]))
        if k in ['short','long','mirror'] and o['complete']:
            tests={c:probe(q['route'],c,H/'runs/exam') for c in 'AB'}
            if len(p)>3:
                deploy,base,slope,*_=fit(t,q['rule'],ii);close(flat(deploy),d['paramsLog'][ii,:18],2e-8)
                for j,start in enumerate(ii):
                    test=tests[p[j+1]];long=base[j,None,None]+test[-1][None,:,None,None]*slope[j,None,None]
                    v=exam(test,long)[0];u=ts[2*j+2];b=ts[2*j+3]
                    visits.append(dict(tag,visit=1+j//2,ground=p[j+1],event=es[j]['event'],sec=t[start,0],long_cm=v[0],
                           e6=es[j]['e6_cm'],first=u['out_cm'],second=b['out_cm']))
            else:
                a,b,c=score_one(q,d,q['rule'],'own',tests);mem.append(dict(a,mode=m))
        cases.append(case)
    for name,x in [('records',files),('cases',cases),('turns',turns),('events',events),('series',series9),('overruns',over),('visits',visits),('memory',mem),('replay',replay)]:
        if x:save(k+'_'+name,x)
    print('PASS',k,len(files),len(turns),len(over),sum(r['ticks'] for r in files),sum(r['checked'] for r in files),flush=True)
if __name__=='__main__':
    for k in sys.argv[1:] or ['dev','short','long','mirror','stress']:study(k)

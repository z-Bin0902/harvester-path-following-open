from diagnose import *
def build_closed():
    folder=H/'build/closed';folder.mkdir(exist_ok=True)
    src=(H/'build/validation/sim.cpp').read_text().replace('#include "fork.hpp"','#include "fork.hpp"\n#include "closed.hpp"')
    src=src.replace('    Path path;Ref v;', '''    std::ofstream audit(std::string(argv[2])+".closed");
    audit<<std::setprecision(13)<<"tick,chosen,j,ey_cm,h,request_v,first_w,v,x,y,permission,s\\n";
    Path path;Ref v;''')
    src=src.replace('            last=ctl.decide','''            bool sample=(k%25==0&&f.s<path.length()-12);
            Core before(mode,ref);
            if(sample)before=ctl;
            last=ctl.decide''').replace('            if(send)plant.bus.write','''            if(sample&&ctl.use>0)
                closed(audit,plant,before,path,cursor,k,event,loaded,soft,prev,nav,rng,noise);
            if(send)plant.bus.write''')
    # Allocate a snapshot only on sampled ticks.
    src=src.replace('Core before(mode,ref);','std::optional<Core> before;').replace('audit,plant,before,path','audit,plant,*before,path')
    (folder/'sim.cpp').write_text('#include <optional>\n'+src)
    cmd=[os.environ.get('CXX','clang++'),'-std=c++17','-O3','-Wall','-Wextra','-Ibuild/validation','-I.','-Ibuild']
    subprocess.run(cmd+[str(folder/'sim.cpp'),'build/validation/replan.cpp','build/validation/core.o','-o',str(folder/'evaluate')],cwd=H,check=True)
def run_closed(q):
    assert not q['miss']
    dest=raw(q).with_suffix('.closed.csv')
    with tempfile.TemporaryDirectory(dir=H/'build') as tmp:
        f=Path(tmp)/'run.csv'
        args=[str(H/'build/closed/evaluate'),str(H/'paths'/(q['path']+'.txt')),str(f)]+[str(q[k]) for k in 'mode kind seed z lag ref event phase soft miss probe alt'.split()]
        subprocess.run(args,check=True)
        assert digest(f)==digest(raw(q)),(q['batch'],q['id'])
        Path(str(f)+'.closed').replace(dest)
    d=pd.read_csv(dest,dtype=float)
    check=dict(batch=q['batch'],id=q['id'],rows=len(d),raw=str(dest.relative_to(H)),sha256=digest(dest))
    if not len(d):return [],check
    x,y=[d[d.chosen==i].reset_index(drop=True) for i in (0,1)]
    close(x.tick,y.tick)
    t=pd.read_csv(raw(q))
    idx=(y.tick+y.j).astype(int);active=idx<len(t)
    close(t.ey.values[idx[active]]*100,y.ey_cm[active],2e-7)
    close(t.x.values[idx[active]],y.x[active],2e-7)
    close(t.held_omega.values[idx[active]-1],y.first_w[active])
    close(t.held_v.values[idx[active]-1],y.request_v[active])
    assert np.all(x.j.values.reshape(-1,16)==np.arange(1,17))
    row=[]
    for i in range(0,len(y),16):
        a,b=x.iloc[i:i+16],y.iloc[i:i+16]
        r=int(a.tick.iloc[0]);p=t.iloc[r]
        row.append(dict(batch=q['batch'],id=q['id'],tick=r,first1=b.first_w.iloc[0],first0=a.first_w.iloc[0],start_cm=p.ey*100,stop=int(t.stop.iloc[-1]),
                    keep_cm=rms(b.ey_cm),smooth_cm=rms(a.ey_cm),keep_peak=abs(b.ey_cm).max(),smooth_peak=abs(a.ey_cm).max(),end_diff_s=b.s.iloc[-1]-a.s.iloc[-1],
                    late=int(r+16>=len(t)),applied_n=(b.permission>0).sum(),raw_closed=check['raw']))
    return row,check
if __name__=='__main__':
    from score import rms
    build_closed()
    jobs=[q for b in datasets for q in read(b) if q['kind']==2 and q['mode']=='checked']
    with ThreadPoolExecutor(max_workers=6) as pool:pairs,checks=zip(*pool.map(run_closed,jobs))
    save('closed_files',checks)
    x=load('decisions')
    d=x.merge(pd.DataFrame([r for group in pairs for r in group]),on=['batch','id','tick'],validate='1:1')
    assert len(d)==len(x)
    close(d.first_w,d.first1)
    close(abs(d.first1-d.first0)>1e-6,d.different)
    d['change']=d.keep_cm-d.smooth_cm;d['worse']=d.change>1;d['better']=d.change< -1
    save('closed',d)
    g=d[d.different].copy()
    g['reversal']=(g.delta< -1)&g.worse;g['predicted_better']=g.delta< -1
    r=g.groupby('batch').agg(n=('tick','size'),starts=('id','nunique'),worse=('worse','sum'),better=('better','sum'),keep=('keep_cm','mean'),smooth=('smooth_cm','mean'),
                delta=('change','mean'),median_delta=('change','median'),beyond_stop=('late','sum'),reversal=('reversal','sum'),open_better=('predicted_better','sum')).reset_index()
    save('closed_stats',r);print(len(d),r.round(2).to_string(index=False))

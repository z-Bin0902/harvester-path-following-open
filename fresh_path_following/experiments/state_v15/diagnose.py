"""Use copies of the checked controller's two actual feasible plans.
Do not change any original trajectories or controller coefficients."""
from supplement import *
from score import load,save,close
import tempfile
datasets=['test_wide','test_tight','new_fresh','new_alternate','new_drift']
def compile_test():
    p=H/'build/validation';folder=H/'build/decision';folder.mkdir(exist_ok=True)
    src=(p/'sim.cpp').read_text().replace('#include "fork.hpp"','#include "fork.hpp"\n#include "decision.hpp"')
    src=src.replace('    Path path;Ref v;', '''    std::ofstream audit(std::string(argv[2])+".plans");
    audit<<std::setprecision(13)<<"tick,chosen,validation,trust,request_v,first_w,cost,expected_cm,real_cm,heading_error_deg,speed_error,known_run,pred_run,disagree_deg,loaded\\n";
    Path path;Ref v;''')
    src=src.replace('            if(send)plant.bus.write', '''            if(k%25==0&&ctl.use>0&&f.s<path.length()-12)
                evaluate(audit,plant,ctl,path,cursor,k,event,loaded,ctl.goalTest,soft);
            if(send)plant.bus.write''')
    (folder/'sim.cpp').write_text(src)
    (folder/'core.hpp').write_text((p/'core.hpp').read_text().replace('struct Core {','struct Core {\n    double goalTest=0;'))
    for name in ('core.cpp','replan.cpp'):
        (folder/name).write_text((p/name).read_text().replace('    planned={drive,turn};','    goalTest=goal;planned={drive,turn};'))
    cmd=[os.environ.get('CXX','clang++'),'-std=c++17','-O3','-Wall','-Wextra','-Ibuild/decision','-Ibuild/validation','-I.','-Ibuild']
    subprocess.run(cmd+[str(folder/k) for k in ('core.cpp','replan.cpp','sim.cpp')]+['-o',str(folder/'evaluate')],cwd=H,check=True)
def task(q):
    dest=raw(q).with_suffix('.plans.csv')
    with tempfile.TemporaryDirectory(dir=H/'build') as tmp:
        f=Path(tmp)/'run.csv'
        args=[str(H/'build/decision/evaluate'),str(H/'paths'/(q['path']+'.txt')),str(f)]+[str(q[k]) for k in 'mode kind seed z lag ref event phase soft miss probe alt'.split()]
        subprocess.run(args,check=True)
        assert digest(f)==digest(raw(q)),(q['batch'],q['id'])
        Path(str(f)+'.plans').replace(dest)
    d=pd.read_csv(dest,dtype=float);x,y=[d[d.chosen==i].reset_index(drop=True) for i in (0,1)]
    close(x.tick,y.tick);assert (y.cost<=x.cost+1.e-6).all()
    assert (x.validation>0).all()
    y['other_expected']=x.expected_cm;y['other_cm']=x.real_cm
    y['delta']=y.real_cm-x.real_cm
    y['pred_delta']=y.expected_cm-x.expected_cm
    y['cost_gain']=x.cost-y.cost
    y['different']=abs(x.first_w-y.first_w)>1e-6
    y['longer']=y.pred_run>y.known_run
    y['batch']=q['batch'];y['id']=q['id'];y['raw']=str(dest.relative_to(H))
    return y,dict(batch=q['batch'],id=q['id'],rows=len(d),raw=str(dest.relative_to(H)),sha256=digest(dest))
if __name__=='__main__':
    compile_test()
    jobs=[q for b in datasets for q in read(b) if q['kind']==2 and q['mode']=='checked']
    with ThreadPoolExecutor(max_workers=6) as pool:pairs,checks=zip(*pool.map(task,jobs))
    save('diagnostic_files',checks)
    x=save('decisions',pd.concat(pairs,ignore_index=True))
    g=x[x.different].copy()
    g['worse']=g.delta>1;g['better']=g.delta< -1
    r=g.groupby('batch').agg(n=('tick','size'),starts=('id','nunique'),worse=('worse','sum'),better=('better','sum'),forecast=('expected_cm','mean'),
             realized=('real_cm','mean'),other=('other_cm','mean'),delta=('delta','mean'),heading=('heading_error_deg','mean')).reset_index()
    save('diagnostic',r);print(len(x),r.round(2).to_string(index=False))

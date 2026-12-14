"""Exploratory action contrast. All paired steering plans start with the same hidden forces."""
from data9 import *
from screen9 import rollout9,coef9
def study():
    cases=[];files=[]
    for q in jobs('mirror')+jobs('long'):
        if q['mode'] not in ['sync','direct']:continue
        p=H/'runs/contrast'/q['scene']/str(q['seed'])/q['mode']/'forks.mat'
        d=load(path(q));t=d['trace'];f=load(p);ix=f['ix'].astype(int)-1;label=f['which'];z=f['out'];n=len(ix)
        u=f['U'];v=f['M'];r=d['rawNav'][ix]
        eq(ix[:101],switches(q,d)[0]+np.arange(101))
        close(z[:,1,0],d['rawNav'][ix+1]);close(u[:,1,0],t[ix,15]);close(u[:,0],d['stage1'][ix,48:53])
        close(u[:,1],d['supportLog'][ix,48:53]);close(u[:,2],t[ix,11,None].repeat(5,axis=1));close(v,d['lookup8'][ix,5:10])
        assert abs(u).max()<=1.05+2e-6 and abs(np.diff(np.concatenate([u[:,2:3,:1].repeat(3,axis=1),u],axis=2),axis=2)).max()<=.105+2e-6
        tag=dict(key(q),scene=q['scene'])
        files.append(dict(tag,mat=str(p.relative_to(H)),sha256=sha(p),n=n))
        # Transform the exact header displacements into their initial body frames for scoring.
        y=100*((z[:,:,-1,1]-r[:,None,1])*np.cos(r[:,None,2])-(z[:,:,-1,0]-r[:,None,0])*np.sin(r[:,None,2]))
        for kind in ['base','twostep']:
            coef,_=coef9(t,ix,kind);pred=[];start=ix[0]
            for j in range(3):
                a=rollout9(t,ix,u[:,j],v,coef,kind)
                pred.append(100*lat(a,a[:,:,3]))
                if j==1:last=a
            pred=np.array(pred).T
            for stage,test in [('early',(label==1)&(ix-start>=20)&(ix-start<30)),('first',label==2),('second',label==3)]:
                m=test;g='A' if q['pattern'][1]=='A' and stage=='early' else 'B'
                side='right' if q['mirror']!=(stage=='second') else 'left'
                p1=pred[m,1];y1=y[m,1];p2=pred[m,2];y2=y[m,2]
                diff=(p1-p2)-(y1-y2);delta=(p1-pred[m,0])-(y1-y[m,0])
                cases.append(dict(tag,model=kind,stage=stage,side=side,ground=g,n=sum(m),
                     cm=rms(p1-y1),mean_cm=(p1-y1).mean(),hold=rms(p2-y2),contrast=rms(diff),change=rms(delta),
                     contrast_truth=rms(y1-y2),change_truth=rms(y1-y[m,0]),contrast_fit=np.dot(p1-p2,y1-y2)/max(1e-12,np.dot(y1-y2,y1-y2)),
                     err_yaw=rms(last[m,1,0]-z[m,1,0,5]),err_v=rms(last[m,1,3]-z[m,1,0,3]),
                     left1=rms(last[m,1,4]-last[m,1,2]-z[m,1,0,6]),right1=rms(last[m,1,4]+last[m,1,2]-z[m,1,0,7])))
    assert len(files)==96 and len(cases)==576
    save('contrast_files',files);x=save('response',cases)
    vals='cm mean_cm hold contrast change contrast_truth change_truth contrast_fit err_yaw err_v left1 right1'.split()
    def group(extra):
        a=x.groupby(['cohort','mode','stage','side','ground','model']+extra)
        means=a[vals].mean();means['starts']=a.n.sum();means['trips']=a.n.size()
        return means.reset_index()
    g=save('response_groups',group([]));save('response_routes',group(['route']))
    print('New starts',sum(r['n'] for r in files))
    print(g[(g.side=='left')|(g.ground=='A')][['cohort','mode','stage','ground','model','cm','contrast','contrast_truth','change','err_yaw','left1','right1','trips']].round(4).to_string(index=False))
if __name__=='__main__':study()

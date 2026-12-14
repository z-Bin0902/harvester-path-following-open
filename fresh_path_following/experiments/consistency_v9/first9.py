from data9 import *
def scene(q):
    d=load(src(q));t=d['trace'];f=load(prefix(q));ix=f['ix'].astype(int)-1
    a=f['which'];n=len(ix)
    eq(ix[:101],switches(q,d)[0]+np.arange(101))
    m=f['M'];u1=f['U'][:,0];u=f['U'][:,1]
    close(u1,d['stage1'][ix,48:53]);close(u,d['supportLog'][ix,48:53]);close(m,d['lookup8'][ix,5:10])
    close(u[:,0],t[ix,15]);close(m[:,0],t[ix,42:44].mean(1))
    close(f['out'][:,1,0],d['rawNav'][ix+1])
    z,mid,cmd,old,prev=series(t)
    G,inv=identify14(t,ix);b,D,C=memory(d,ix);h=d['lookup8'][ix]
    r1,_,loc,lev=rollout(z[ix],u1,prev[ix],old[ix],G,inv,mid=m)
    close(h[:,20:25],lev,2e-6);close(h[:,10:15],r1[:,:5,3],2e-6)
    bank=b[:,None]+(h[:,:5]-h[:,0,None])[:,:,None,None]*C[:,None]
    mix=bank+d['supportLog'][ix,:5,None,None]*D[:,None]
    W=mix+(loc-mix)/(1+lev[:,:,None,None]);Z=states(z[ix],u,prev[ix],W)
    v=d['trackSpeed'][ix,5:]
    r,_,l2,h2=rollout(z[ix],u,prev[ix],old[ix],G,inv,mid=m)
    pure=states(z[ix],u,prev[ix],loc)
    idx=ix[:,None]+np.arange(5)
    re,_,_,_=rollout(z[ix],cmd[idx],prev[ix],old[ix],G,inv,mid=mid[idx])
    res=f['out'][:,1]
    truth=np.concatenate([d['rawNav'][ix,None,:],res],axis=1)
    def body(nav):
        return (nav[:,-1,1]-nav[:,0,1])*np.cos(nav[:,0,2])-(nav[:,-1,0]-nav[:,0,0])*np.sin(nav[:,0,2])
    def signed(nav):
        return 100*body(nav)
    def dist(a,v):
        ang=.1*(a[:,1:,0]+a[:,:-1,0]).cumsum(1)
        psi=ang-.05*(a[:,1:,0]+a[:,:-1,0])
        return 20*(v*np.sin(psi)+.5*(a[:,1:,1]+a[:,:-1,1])*np.cos(psi)).sum(1)
    def avg(r):return .5*(r[:,1:,3]+r[:,:-1,3])
    y=signed(truth);valid=(a==1)&(ix>=ix[0]+30)
    base=setting(q);miss=int(peak(t[ix[valid],2]*100)>5)
    x=pd.DataFrame(dict(base,miss=miss,row=ix+1,sec=(ix-ix[0])/5,stage=np.array(['start','first','second'])[a-1],
          ey=100*t[ix,2],signed=y,drive=d['decision'][ix,9],mass=d['decision'][ix,10],leverage=lev.mean(1),weight=d['supportLog'][ix,:5].mean(1),
          cmd=cmd[ix],du=t[ix,45],mid=mid[ix],ref=d['additional'][ix,1],dv=t[ix,51]-t[ix-1,51],slip=h[:,15],speed=t[ix,40],
          change=np.abs(u1-u).mean(1),replan=np.abs(u-cmd[idx]).mean(1),mid_change=np.abs(m-mid[idx]).mean(1),
          fusion=dist(Z,v)-y,pure=dist(pure,v)-y,full=dist(pure,avg(r1))-y,aligned=dist(r,avg(r))-y,
          exact=100*lat(r,r[:,:,3])-y,observed=100*lat(re,re[:,:,3])-signed(d['rawNav'][ix[:,None]+np.arange(6)]),
          mid_true=dist(Z,avg(truth))-y,lat_true=dist(truth[:,:,[5,4]],v)-y,
          integ=dist(truth[:,:,[5,4]],avg(truth))-y,
          longitudinal=20*(v-avg(truth)).sum(1),long_pure=20*(avg(r)-avg(truth)).sum(1)))
    for j in [1,3,5]:
        x['left'+str(j)]=r[:,j,4]-r[:,j,2]-truth[:,j,6]
        x['right'+str(j)]=r[:,j,4]+r[:,j,2]-truth[:,j,7]
        x['r'+str(j)]=r[:,j,0]-truth[:,j,5]
        x['l'+str(j)]=r[:,j,1]-truth[:,j,4]
        x['v'+str(j)]=r[:,j,3]-truth[:,j,3]
        x['fusion_l'+str(j)]=Z[:,j,1]-truth[:,j,4]
    return x
def study():
    files=[];xs=[]
    for q in jobs('prefix'):
        x=scene(q);xs.append(x);files.append(dict(setting(q),source='../lookup_v8/'+str(src(q).relative_to(B)),old_sha=sha(src(q)),mat=str(prefix(q).relative_to(H)),sha256=sha(prefix(q)),n=len(x)))
    save('prefix_files',files);x=save('forecast',pd.concat(xs))
    x['window']=np.select([x.stage!='start',x.sec<4,x.sec<5,x.sec<6,x.sec<8,x.sec<12], [x.stage,'0-4','4-5','5-6','6-8','8-12'],'12-20')
    keep='fusion pure full aligned exact observed mid_true lat_true integ longitudinal long_pure left1 right1 r1 l1 v1 left3 right3 r3 l3 v3 left5 right5 r5 l5 v5'.split()
    for tags,k in [(['target','side','window'],'windows'),(['target','side','window','miss'],'miss'),(['origin','target','side','window','miss'],'origins')]:
        g=x.groupby(tags);a=g[keep].agg(lambda v:np.sqrt((v**2).mean()))
        a[['n','trips']]=g.agg(n=('row','size'),trips=('scene','size'));a['trips']=g.apply(lambda v:len(v[['route','seed','scene']].drop_duplicates()),include_groups=False)
        for c in ['change','replan','mid_change','leverage','weight','mass','drive','ref']:a[c]=g[c].mean()
        save(k,a.reset_index())
    print(len(x),'starts',flush=True)
if __name__=='__main__':study()

from data9 import *
def forkfile(q):return H/'runs/fork'/q['scene']/str(q['seed'])/'branches.mat'
def study(part=False):
    data=[];files=[]
    for q in jobs('prefix'):
        file=forkfile(q)
        if part and not file.exists():continue
        f=load(file);original=load(src(q));t=original['trace'];start=switches(q,original)[0]
        s=setting(q);eq(f['starts'],1+np.array([start,start+20]))
        files.append(dict(s,mat=str(file.relative_to(H)),sha256=sha(file)))
        cols=np.r_[0:35,37:61]
        for j in [0,1]:
            for i,m in enumerate(f['labels']):
                z=f['Z'][:,:,i,j]
                if i>=10 and j==1:assert np.isnan(z).all();continue
                z=z[:101-20*j];eq(z[:1,:12],t[start+20*j:start+20*j+1,:12])
                assert np.isfinite(z[:,2]).all()
                if not i:eq(z[:,cols],t[start+20*j:start+101,cols])
                if i in (8,9):close(z[:,42:44].mean(axis=1),t[start+20*j:start+101,42:44].mean(axis=1))
                if i>=10:eq(z[0,:16],t[start+20*j,:16])
                close((z[:,43]-z[:,42])/2,z[:,15]);close(z[:,17],0.)
                assert max(abs(z[:,45]))<=.105+1e-9 and max(abs(z[:,15]))<=1.05+1e-9
                a=30-j*20;e=z[:,2]*100;l=e[a:];pre=t[start:start+20*j,2]*100;early=np.r_[pre,e[:a+1]]
                data.append(dict(s,offset=j*4,method=m,nsteps=len(z),early=rms(early),initial=int(np.isfinite(bandwindow(early))),
                    rms620=rms(l),peak620=peak(l),stable=int(peak(l)<=5+1e-11),speed620=z[a:,40].mean(),worst_s=(a+20*j+np.argmax(abs(l)))/5,
                    peak48=peak(e[20-20*j:41-20*j]),slew48=sum(abs(z[20-20*j:41-20*j,45])>=.105-1e-9),post=rms(e[-31:]),mean_ms=z[:,61].mean()))
    x=pd.DataFrame(data)
    cols=['origin','scene','seed','offset'];p=x.set_index(cols);sync=p[p.method=='sync']
    x['delta']=x.rms620.values-sync.loc[p.index].rms620.values
    x['rescued']=np.maximum(0,x.stable.values-sync.loc[p.index].stable.values);x['lost']=np.maximum(0,sync.loc[p.index].stable.values-x.stable.values)
    def group(ix):
        return x.groupby(ix).agg(n=('route','size'),early=('early','mean'),initial=('initial','sum'),rms620=('rms620','mean'),peak620=('peak620','mean'),stable=('stable','sum'),rescued=('rescued','sum'),lost=('lost','sum'),
             speed620=('speed620','mean'),slew48=('slew48','mean'),delta=('delta','mean'),wins=('delta',lambda d:sum(d<-1e-10)),post=('post','mean'),ms=('mean_ms','mean')).reset_index()
    y=group(['offset','target','side','method'])
    if not part:
        assert len(files)==96 and len(x)==2304
        save('fork_files',files);save('fork',x);save('fork_groups',y);save('fork_origin',group(['origin','offset','target','side','method']))
    print(len(files),len(x))
    print(y.query("side=='right' and target=='A'")['offset method n early rms620 peak620 stable rescued lost slew48 wins ms'.split()].round(3).to_string(index=False))
    print(y[y.offset==0].pivot_table(index='method',columns=['target','side'],values=['rms620','stable','early']).round(3).to_string())
if __name__=='__main__':study('--part' in sys.argv)

"""Post hoc: change policy only at 6.4 m before one soft exit, no earlier changes."""
from data9 import *
def study(part=False):
    rows=[];files=[]
    for q in jobs('mirror')+jobs('long'):
        if q['mode']!='sync':continue
        p=H/'runs/exits'/q['scene']/str(q['seed'])/'exits.mat'
        if part and not p.is_file():continue
        f=load(p);d=load(path(q));t=d['trace'];turn=int(f['turn'])
        tag=dict(key(q),scene=q['scene']);del tag['mode']
        files.append(dict(tag,mat=str(p.relative_to(H)),sha256=sha(p)))
        eq(f['gates'],d['gates']);cols=np.r_[0:35,37:61]
        assert turn==19+2*(q['pattern'][0]=='B')
        for j in (0,1):
            a=f['gates'][turn-1+j];start=int(f['starts'][j])-1;assert start==np.searchsorted(t[:,1],a[2]-6.4)
            ref=t[start:start+90]
            for i,m in enumerate(f['labels']):
                z=f['Z'][:,:,i,j];eq(z[0,:12],ref[0,:12]);u=z[:,15];mid=z[:,42:44].mean(1)
                if i==0:eq(z[:,cols],ref[:,cols])
                if i==4:close(mid,ref[:,42:44].mean(1))
                close((z[:,43]-z[:,42])/2,u);close(z[:,17],0.)
                assert max(abs(z[:,45]))<=.105+1e-9 and max(abs(u))<=1.05+1e-9
                mask=(z[:,1]>=a[2])&(z[:,1]<a[3]);assert z[-1,1]>=a[3] and mask.sum()>10
                e=100*z[mask,2];dh=100*z[z[:,1]<a[2],2]
                rows.append(dict(tag,order=j+1,turn=turn+j,arm=m,start=start+1,n=mask.sum(),rms_cm=rms(e),peak=peak(e),
                    pre_cm=rms(dh),v=z[mask,40].mean(),first_cmd=u[0],mid_change=np.mean(abs(mid-ref[:,42:44].mean(1))),
                    steering_change=np.mean(abs(u-ref[:,15]))))
    x=pd.DataFrame(rows)
    x['delta']=x.rms_cm-x.groupby(['scene','seed','order']).rms_cm.transform('first')
    def group(key):
        return x.groupby(['cohort','order']+key+['arm']).agg(n=('turn','size'),cm=('rms_cm','mean'),peak=('peak','mean'),
              avg_change=('delta','mean'),median_change=('delta','median'),down=('delta',lambda d:sum(d<-1e-9)),up=('delta',lambda d:sum(d>1e-9)),v=('v','mean')).reset_index()
    g=group([]);print(g.round(4).to_string(index=False))
    if not part:
        assert len(rows)==576 and len(files)==48
        save('exit_files',files);save('exits',rows);save('exit_groups',g);save('exit_routes',group(['route']));save('exit_seeds',group(['seed']))
        for k in ('mirror','long'):
            a=tab(k+'_cases');a=a[a['mode']=='sync'].set_index(['scene','seed'])
            for j,c in enumerate(['last_out_cm','last_second']):
                b=x[(x.cohort==k)&(x.order==j+1)&(x.arm=='sync')].set_index(['scene','seed'])
                close(a.loc[b.index,c].values,b.rms_cm.values)
if __name__=='__main__':study('--part' in sys.argv)

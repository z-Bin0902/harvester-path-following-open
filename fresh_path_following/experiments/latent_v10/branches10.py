"""Audit matched closed-loop interventions after a common measured history."""
from data10 import *
def compare():
    rows=[];files=[]
    for q in jobs('intervention'):
        f=H/'runs/intervention'/q['scene']/str(q['seed'])/'compare.mat'
        d=load(f);src=load(path(q));Z=d['Z'];b=int(d['start'])-1
        s=src['trace'][b:b+151];idx=np.r_[0:35,37:61]
        np.testing.assert_equal(s[:,idx],Z[:,idx,0]);close(src['truthForce'][b],d['startX'][8:10])
        a=Z[0,:12,0];np.testing.assert_equal(Z[0,:12],np.tile(a[:,None],(1,7)))
        assert list(d['labels'])==['trust','light','slow','joint','static','first','stage']
        close(Z[0,15,5],Z[0,15,6]);close(Z[0,15,5],src['stage1'][b,48]);close(Z[0,15,0],Z[0,15,1])
        assert Z[:,15,:].__abs__().max()<=1.050001 and abs(Z[:,45,:]).max()<.105001
        assert (Z[:,:,0][:,37]==2100).all() and (Z[:,:,1][:,37]==200).all()
        g=d['gates'][2];base=dict(cohort=q['cohort'],route=q['route'],seed=q['seed'],scene=q['scene'],target=q['pattern'][1])
        files.append(dict(base,mat=str(f.relative_to(H)),sha256=sha(f),start=b+1,n=len(d['labels'])))
        for j,m in enumerate(d['labels']):
            t=Z[:,:,j];s=t[:,1]-t[0,1];e=t[:,2]*100;sec=t[:,0]-t[0,0]
            assert np.all(np.diff(s)>0) and t[-1,1]>g[3] and s[-1]>30
            out=(t[:,1]>=g[2])&(t[:,1]<g[3]);i=30+abs(e[30:101]).argmax()
            a=t[out];slew=abs(a[:,45])>=.104999
            rows.append(dict(base,branch=m,first_u=t[0,15],rms32=rms(e[:17]),new6=rms(e[:31]),rms620=rms(e[30:101]),
                peak620=peak(e[30:101]),stable=int(peak(e[30:101])<=5+1e-11),rms1420=rms(e[70:101]),
                peak_s=sec[i],peak_dist_m=t[i,1]-g[2],peak_outside=int(out[i]),rms10m30=rms(np.interp(np.arange(100,301)/10,s,e)),
                out_cm=rms(a[:,2]*100),out_peak=peak(a[:,2]*100),out_band=int(peak(a[:,2]*100)<=5+1e-11),out_speed=a[:,40].mean(),
                exit_s=np.interp(g[3],t[:,1],sec),ramp_points=int(slew.sum()),slew_frac=slew.mean(),out_ref=d['R'][out,j].mean(),
                mean_ms=t[:,61].mean(),max_ms=t[:,61].max(),first_effect_mm=1000*(t[1,2]-Z[1,2,0]),end32_mm=1000*(t[16,2]-Z[16,2,0])))
    save('branch_files',files);x=save('branches',rows)
    ref=x[x.branch=='trust'].set_index(['scene','seed'])
    tab0=x.set_index(['scene','seed'])
    for c in ('new6','rms620','out_cm','out_peak','rms32','exit_s','rms10m30'):
        x['delta_'+c]=tab0[c].to_numpy()-ref[c].reindex(tab0.index).to_numpy()
        x['better_'+c]=(x['delta_'+c]<-1e-10).astype(int)
    save('branch_pairs',x)
    y=x.groupby(['cohort','target','branch']).agg(n=('seed','size'),**{v:(v,'mean') for v in 'new6 rms620 rms1420 rms10m30 rms32 out_cm peak620 out_peak out_speed out_ref ramp_points slew_frac exit_s mean_ms delta_exit_s'.split()},
       **{v:(v,'sum') for v in ['stable','out_band','peak_outside']+list(x.filter(like='better_').columns)}).reset_index()
    save('branch_groups',y)
    print('PASS',len(x),'windows from',len(files),'prefixes')
if __name__=='__main__':compare()

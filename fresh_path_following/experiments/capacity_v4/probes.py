from common import *
def run():
    arms=[];events=[];audit=[]
    for r,ss in OLD.items():
        for s in ss:
            folder=H/'runs/probes'/f'r{r}_shock'/str(s)
            assert read(folder/'checked.json')['verified']
            src=archive(r,s);v=load(src);master=v['trace']
            for f in sorted(folder.glob('*.mat')):
                o=load(f);i=int(o['tick'])-1;z=o['Z'];a=o['A']
                key=dict(route=r,seed=s,part=f.stem)
                eq(z[0,:12],master[i,:12])
                close(z[1:,11],z[:-1,15]);close(z[:,17],0)
                assert max(abs(z[:,15]))<=1.05+1e-9 and max(abs(z[:,45]))<=.105+1e-9
                audit.append(dict(key,source=str(src.relative_to(V)),source_hash=sha(src),mat=str(f.relative_to(H)),sha256=sha(f)))
                if 'shift' in o:
                    d=o['shift'];g=o['g'];prog=o['program']
                    eq(a,master[:i,:3]);eq(prog[:len(z)],o['speed'][:len(prog)])
                    if d==0:
                        eq(z[:,cols],master[i:i+len(z),cols]);eq(o['Q'],v['paramsLog'][i:i+len(z)])
                    if np.isfinite(d):
                        eq(np.sort(prog),np.sort(v['additional'][i:i+len(prog),1]))
                    else:eq(prog,2)
                    t=np.vstack((a,z[:,:3]));pos=t[:,1];e=t[:,2]*100
                    arc=e[(pos>=g[1])&(pos<g[2])];turn=e[(pos>=g[0])&(pos<g[3])]
                    j=next(iter(np.flatnonzero(pos>=g[3])),len(t));ext=e[j:j+31]
                    hit=int(np.isfinite(bandwindow(ext)));valid=int(j<len(t))
                    arms.append(dict(key,turn=int(o['turn']),start_s=z[0,0],shift_s=d*.2 if np.isfinite(d) else np.nan,
                       reduced_ticks=sum(prog<2),delivered_ticks=sum(o['speed'][:len(prog)]<2),observed=valid,exit_window=int(len(ext)==31),
                       arc_cm=rms(arc),peak_cm=peak(turn),retained=hit,joint=int(hit and rms(arc)<=11.5),
                       window_end_s=t[-1,0],exit_rms_cm=rms(ext)))
                else:
                    eq(a[:,cols],master[i:i+len(z),cols]);eq(a[0,np.setdiff1d(cols,[37])],z[0,np.setdiff1d(cols,[37])])
                    eq(z[:,37],master[i-1,37]);assert np.all(z[:,37]!=a[:,37])
                    ea=100*a[:31,2];ez=100*z[:31,2]
                    events.append(dict(key,group='v3_holdout' if r>=300000 else 'older',start_s=z[0,0],
                      keep_kg=z[0,37],step_kg=a[0,37],rms_step_cm=rms(ea),rms_keep_cm=rms(ez),
                      delta_cm=rms(ea)-rms(ez),peak_step_cm=peak(ea),peak_keep_cm=peak(ez),diff_rms_cm=rms(ea-ez),
                      step_band=int(np.isfinite(bandwindow(ea))),keep_band=int(np.isfinite(bandwindow(ez))),
                      last_step_cm=peak(ea[-6:]),last_keep_cm=peak(ez[-6:])))
    a=save('shifts',arms);b=save('payload',events);save('probe_records',audit)
    assert len(a)==72 and len(b)==36
    print(save('shift_groups',a.groupby(['route','part']).agg(n=('seed','size'),observed=('observed','sum'),arc=('arc_cm','mean'),mean_peak=('peak_cm','mean'),worst=('peak_cm','max'),retained=('retained','sum'),joint=('joint','sum')).reset_index()).round(2).to_string(index=False))
    print(save('payload_groups',b.groupby(['group','part']).agg(n=('seed','size'),step=('rms_step_cm','mean'),keep=('rms_keep_cm','mean'),delta=('delta_cm','mean'),step_band=('step_band','sum'),keep_band=('keep_band','sum'),step_peak=('peak_step_cm','max'),keep_peak=('peak_keep_cm','max')).reset_index()).round(3).to_string(index=False))
if __name__=='__main__':run()

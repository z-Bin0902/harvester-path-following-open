"""Post-registration paired interventions. Offline switches are never policy inputs."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data5 import *
from scoring import switches,cols
from identify import inputs,EXT,flat
def score(partial=False):
    rows=[]
    for job in jobs('test'):
        if job['pattern'] not in ['ABA','BAB'] or job['mode']!='anchor':continue
        folder=H/'runs/fork'/job['scene']/str(job['seed'])
        if partial and not (folder/'checked.json').exists():continue
        assert read(folder/'checked.json')['verified']
        orig=load(raw(job));t=orig['trace'];x,y,c=inputs(t);f=np.c_[x,x*c[:-1,None]]
        for num,start in enumerate(switches(job,orig)):
            no=3+num*2;g=orig['gates'][no-1]
            for m in ['live','read','fixed','write']+(['recent'] if num else []):
                file=folder/f'turn{no}_{m}.mat';d=load(file);z=d['Z'];u=d['Q']
                assert d['tick']==start+1 and d['turn']==no
                eq(d['g'],g);eq(z[0,cols],t[start,cols]);eq(z[1,:12],t[start+1,:12])
                eq(z[1:,11],z[:-1,15]);close(z[:,17],0);assert abs(z[:,15]).max()<=1.05+1e-9 and abs(z[:,45]).max()<=.105+1e-9
                assert np.all(z[:,10]==1) and np.all(z[:,54]==1)
                if m=='live':
                    trueX=d['startX'];eq(z[:,cols],t[start:start+len(z),cols]);eq(u,orig['paramsLog'][start:start+len(z),:34])
                eq(d['startX'],trueX)
                q=slice(0,300)
                if m=='write':q=slice(0,start)
                if m=='recent':q=slice(start-300,start)
                coef=np.linalg.solve(f[q].T@f[q]+EXT,f[q].T@y[q]);close(d['stored'],coef,1e-8)
                if m=='fixed':eq(u[:,:18],np.broadcast_to(u[0,:18],u[:,:18].shape))
                if m=='read':
                    slip=inputs(z)[2]
                    close(u[1:,:18],flat(coef[:6]+slip[1:,None,None]*coef[6:]),1e-8)
                e=z[:,2]*100;pos=z[:,1];arc=e[(pos>=g[1])&(pos<g[2])];ex=e[pos>=g[3]][:31];hit=int(np.isfinite(bandwindow(ex)))
                rows.append(dict(pattern=job['pattern'],route=job['route'],seed=job['seed'],turn=no,mode=m,start_s=z[0,0],arc=rms(arc),peak=peak(e[pos<g[3]]),rms6=rms(e[:31]),band6=int(np.isfinite(bandwindow(e[:31]))),
                    retained=hit,full=int(len(ex)==31),joint=int(hit and rms(arc)<=11.5),mat=str(file.relative_to(H)),sha256=sha(file)))
    a=pd.DataFrame(rows)
    h=a.merge(a[a['mode']=='live'][['pattern','route','seed','turn','arc','full']].rename(columns={'arc':'base','full':'base_full'}),on=['pattern','route','seed','turn'],validate='many_to_one')
    h['delta']=(h.arc-h.base).where((h.full*h.base_full)==1)
    g=h.groupby(['pattern','turn','mode']).agg(n=('route','size'),full=('full','sum'),arc=('arc','mean'),peak=('peak','max'),rms6=('rms6','mean'),band6=('band6','sum'),joint=('joint','sum'),paired=('delta','count'),vs_live=('delta','mean'),live_wins=('delta',lambda q:sum(q>1e-9))).reset_index()
    if not partial:
        assert len(a)==432;save('forks',h);save('fork_groups',g)
    print(g.round(2).to_string(index=False))
if __name__=='__main__':score('--partial' in sys.argv)

from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from identify import *
from scoring import cols
def score(partial=False,exiting=False):
    rows=[]
    for q in jobs('extended/schedule'):
        if q['mode']!='adaptive':continue
        folder=H/'runs'/('exit' if exiting else 'repeat')/q['scene']/str(q['seed'])
        if partial and not (folder/'checked.json').exists():continue
        assert read(folder/'checked.json')['verified']
        src=load(raw(q));t=src['trace'];x,y,c=inputs(t);f=np.c_[x,x*c[:-1,None]]
        for point in [1,2]:
            no=(19+2*int(q["pattern"][0]=="B")) if exiting else 18+point*2
            g=src['gates'][no-1];start=np.flatnonzero(t[:,1]>=g[2 if exiting and point==2 else 0]-6.4)[0]
            for m in ['live','latest','early','read','earlyread']:
                file=folder/(f'point{point}_{m}.mat' if exiting else f'turn{no}_{m}.mat');d=load(file);z=d['Z'];a=d['Q']
                eq(z[0,cols],t[start,cols]);eq(z[1,:12],t[start+1,:12]);eq(d['g'],g)
                assert d['tick']==start+1 and no==d['turn']
                eq(z[1:,11],z[:-1,15]);close(z[:,17],0);eq(z[:,10],1);eq(z[:,54],1)
                assert abs(z[:,15]).max()<=1.05+1e-9 and abs(z[:,45]).max()<=.105+1e-9
                if m=='live':
                    X=d['startX'];eq(z[:,cols],t[start:start+len(z),cols]);eq(a,src['paramsLog'][start:start+len(z),:34])
                eq(X,d['startX'])
                stop=300 if m.startswith('early') else start//10*10
                C=np.linalg.solve(f[:stop].T@f[:stop]+EXT,f[:stop].T@y[:stop]);close(C,d['stored'],2e-8)
                if m.endswith('read'):
                    bank=C[:6]+inputs(z)[2][1:,None,None]*C[6:]
                    close(flat(bank),a[1:,:18],2e-8)
                pos=z[:,1];e=100*z[:,2];arc=e[(pos>=g[1])&(pos<g[2])];whole=e[(pos>=g[0])&(pos<g[3])]
                ex=e[pos>=g[3]][:31];passed=np.isfinite(bandwindow(ex));out=e[(pos>=g[2])&(pos<g[3])]
                if exiting and point==2:
                    assert g[1]<pos[0]<g[2]
                    mask=(t[:start,1]>=g[1])&(t[:start,1]<g[2])
                    arc=np.r_[t[:start,2][mask]*100,arc];whole=np.r_[t[:start,2][t[:start,1]>=g[0]]*100,whole]
                parts=[e[(pos>=lo)&(pos<hi)] for lo,hi in zip(g[:-1],g[1:])]
                if exiting and point==2:
                    parts[0]=100*t[:start,2][(t[:start,1]>=g[0])&(t[:start,1]<g[1])]
                    parts[1]=arc
                cost=[np.sum(p*p) for p in parts]
                rows.append(dict(route=q['route'],seed=q['seed'],pattern=q['pattern'],target=q['pattern'][no//2-1],turn=no,point=point,mode=m,full=int(len(ex)==31),
                    turn_cm=rms(whole),peak=peak(whole),joint=int(passed and rms(arc)<=11.5),retained=int(passed),arc=rms(arc),turnout=rms(out),
                    entry_sq=cost[0],arc_sq=cost[1],turnout_sq=cost[2],n=len(whole),mat=str(file.relative_to(H)),sha256=sha(file)))
    b=pd.DataFrame(rows)
    h=b.groupby((['point'] if exiting else ['target'])+['mode']).agg(count=('turn','size'),full=('full','sum'),arc=('arc','mean'),turn_cm=('turn_cm','mean'),peak=('peak','max'),joint=('joint','sum'),turnout=('turnout','mean'),entry_sq=('entry_sq','sum'),arc_sq=('arc_sq','sum'),turnout_sq=('turnout_sq','sum')).reset_index()
    h['turnout_share']=h.turnout_sq/(h.turnout_sq+h.entry_sq+h.arc_sq)
    print(h.round(3).to_string(index=False))
    if not partial:
        assert len(b)==240
        if exiting:
            save('exit_forks',b);save('exit_groups',h)
            save('exit_by_start',b.groupby(['pattern','point','mode']).agg(n=('route','size'),arc=('arc','mean'),turn_cm=('turn_cm','mean'),peak=('peak','max'),joint=('joint','sum'),turnout=('turnout','mean')).reset_index())
            return
        save('repeat_forks',b);save('repeat_groups',h)
        save('repeat_by_start',b.groupby(['pattern','turn','target','mode']).agg(n=('route','size'),full=('full','sum'),arc=('arc','mean'),turn_cm=('turn_cm','mean'),peak=('peak','max'),joint=('joint','sum'),turnout=('turnout','mean')).reset_index())
if __name__=='__main__':score('--partial' in sys.argv,'--exit' in sys.argv)

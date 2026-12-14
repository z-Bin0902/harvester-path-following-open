"""Follow up all switches and mark any controller step exceeding the 200 ms budget."""
from scipy.io import loadmat
from aggregate6 import *
def review():
    rows=[];late=[]
    for cohort in STUDY:
        for q in jobs(('speed/' if cohort in ('timing','continued','speedtest') else '')+cohort):
            file=raw(q);d=loadmat(file,variable_names=['trace','cuts','result'],simplify_cells=True);t=d['trace']
            for j in np.flatnonzero(t[:,61]>200):late.append(dict(key(q),tick=j+1,time=t[j,0],control_ms=t[j,61],file=str(file.relative_to(H))))
            if cohort!='speedtest' or q['pattern'] not in ('ABA','BAB'):continue
            i=switches(q,d)[0];e=100*t[i:i+61,2];assert len(e)==61
            bad=np.flatnonzero(abs(e)>5+1e-11);last=(bad[-1] if len(bad) else -1)
            done=np.flatnonzero(np.convolve((abs(e)<=5+1e-11).astype(int),np.ones(6),'valid')==6)+5;done=done[done>=30]
            rows.append(dict(key(q),peak6=peak(e[:31]),at6=e[30],min_end=min(e[25:31]),max_end=max(e[25:31]),end6=int(np.isfinite(bandwindow(e[:31]))),
                last_above12_s=last/5 if last>=0 else np.nan,next_full_s=done[0]/5 if len(done) else np.nan,at8=int(np.isfinite(bandwindow(e[10:41]))),at12=int(np.isfinite(bandwindow(e[30:61]))),
                file=str(file.relative_to(H))))
    save('window_followup',rows);save('timing_overruns',late)
if __name__=='__main__':review()

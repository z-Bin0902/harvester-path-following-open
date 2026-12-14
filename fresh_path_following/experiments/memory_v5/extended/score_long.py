from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data5 import *
from retention import probe,exam
from identify import fit
from scoring import audit
from plan_long import prepare,R
def main(partial):
    prepare();trips=[];blocks=[];records=[];exams=[];bends=[];ref={}
    for r in R:
        if partial and not (H/'runs/long_exam'/f'{r}.mat').exists():continue
        tests={c:probe(r,c,'long_exam') for c in 'AB'}
        f=H/'runs/long_exam'/f'{r}.mat'
        exams.append(dict(route=r,seed='—',mode='A · B · C',mat=str(f.relative_to(H)),sha256=sha(f)))
        for q in jobs('extended/schedule'):
            if q['route']!=r:continue
            p=q['pattern'];file=raw(q);j=file.with_name('outcome.json')
            if partial and not j.exists():continue
            o=read(j);d=load(file);t=d['trace'];m=q['mode'];g=d['gates']
            i=(q['seed'],p)
            if i not in ref:ref[i]=d
            times,fail=audit(q,d,o,ref[i]);assert len(g)==22 and len(times)==10 and o['plannedTurns']==22
            a,b=metrics(key(q),d,o);a['planned_exits']=22;a['all_turns']=int(a['joint']==22)
            a.update(minutes=t[-1,0]/60,fail=fail,over200=sum(t[:,61]>200),max_ms=t[:,61].max(),p99_ms=np.percentile(t[:,61],99))
            trips.append(a);bends.extend(b)
            records.append(dict(key(q),ticks=len(t),mat=str(file.relative_to(H)),sha256=sha(file),outcome_sha256=sha(j)))
            starts=times[times<len(t)];deploy,slow,slope,_,_,_=fit(t,m,starts)
            for ind,j0 in enumerate(starts):
                phase=ind+1;c=p[phase];test=tests[c]
                pred=slow[ind,None,None]+test[-1][None,:,None,None]*slope[ind,None,None]
                old=exam(test,pred)[0];use=exam(test,deploy[ind:ind+1])[0]
                a0,a1=b[2*phase:2*phase+2]
                mask=(t[:,1]>=g[2*phase,0])&(t[:,1]<g[2*phase+1,3])
                blocks.append(dict(key(q),target=c,phase=phase+1,kind='new' if phase%2 else 'back',visit=ind//2+1,when_s=t[j0,0],
                    first=a0['arc_RMS_cm'],second=a1['arc_RMS_cm'],pair=rms(t[mask,2]*100),peak=peak(t[mask,2]*100),joint=a0['joint']+a1['joint'],
                    recall_cm=old[0],yaw_rad_s=old[1],lat_m_s=old[2],deployed_cm=use[0]))
        ref.clear()
    a=pd.DataFrame(trips);b=pd.DataFrame(blocks)
    if not len(a):return
    h=a.groupby(['pattern','mode']).agg(n=('route','size'),complete=('complete','sum'),minutes=('minutes','mean'),min_minutes=('minutes','min'),max_minutes=('minutes','max'),joint=('joint','sum'),retained=('retained','sum'),rms=('whole_RMS_cm','mean'),peak=('whole_peak_cm','max'),all_pass=('all_turns','sum'),over200=('over200','sum'),ticks=('ticks','sum')).reset_index()
    if not partial:
        assert len(a)==72 and len(b)==720 and len(bends)==1584
        save('long_cases',a);save('long_turns',bends);save('long_records',records);save('long_exam_records',exams);save('long_visits',b);save('long_groups',h)
        save('long_curves',b.groupby(['pattern','mode','kind','visit']).agg(n=('route','size'),first=('first','mean'),second=('second','mean'),pair=('pair','mean'),joint=('joint','sum'),recall_cm=('recall_cm','mean'),deployed_cm=('deployed_cm','mean')).reset_index())
        rows=[]
        for (p,m,k),x in b.groupby(['pattern','mode','kind']):
            for j in ['recall_cm','first','second','pair','deployed_cm']:
                y=x.pivot(index=['route','seed'],columns='visit',values=j);diff=y[5]-y[1];by=diff.groupby(level=0).mean()
                rows.append(dict(pattern=p,mode=m,kind=k,metric=j,n=len(diff),first=y[1].mean(),last=y[5].mean(),change=diff.mean(),better=sum(diff< -1e-9),tie=sum(abs(diff)<=1e-9),routes=sum(by< -1e-9)))
        save('long_contrasts',rows)
    print(h.round(3).to_string(index=False))
if __name__=='__main__':main('--partial' in sys.argv)

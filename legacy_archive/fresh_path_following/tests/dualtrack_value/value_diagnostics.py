"""Pair complete trips explicitly and check the learned signal against observed returns."""
import csv
import numpy as np
from analyze_value import OUT,ARMS,metrics


def analyze():
    scores=OUT/'scores'
    with (scores/'逐场成绩.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    match=[];calibration=[]
    for cohort,mode in [('historical','adverse'),('new','adverse'),('new','mechanical')]:
        arms={arm:{(r['road'],r['seed']):r for r in rows if
                   (r['stage'],r['cohort'],r['mode'],r['arm'],r['complete'])==('runs',cohort,mode,arm,'True')}
              for arm in ARMS}
        common=sorted(set.intersection(*(set(d) for d in arms.values())))
        for arm,rr in arms.items():
            match.append(dict(cohort=cohort,mode=mode,arm=arm,common=len(common),
                        rms_cm=np.mean([float(rr[k]['rms_cm']) for k in common]),
                        arc_cm=np.mean([float(rr[k]['arc_cm']) for k in common]),
                        retained=sum(int(rr[k]['retained']) for k in common),planned=6*len(common)))
    for arm in ARMS:
        parts=[];early=0;total=0;ticks=0;updates=[];starts=[]
        for f in sorted((OUT/'runs/new').glob(f'*/adverse/{arm}/*/run.mat')):
            a=metrics.saved(f,['learnLog','t']);d=a['learnLog'];t=a['t']
            moves=d[:,10]>0;early+=int(np.sum(moves&(t<20)));total+=int(np.sum(moves));ticks+=len(t)
            if moves.any():starts.append(t[moves][0])
            realized=np.zeros_like(t)
            for i in range(len(t)-2,-1,-1):realized[i]=d[i+1,0]+.985*realized[i+1]
            use=(t>=20)&(t<=t[-1]-20)
            parts.append(np.column_stack((d[use,1],realized[use])))
            updates.append(d[-1,4])
        array=np.vstack(parts)
        calibration.append(dict(arm=arm,control_ticks=ticks,active_actions=total,active_in_first_20s=early,
            first_active_min_s=min(starts) if starts else None,first_active_max_s=max(starts) if starts else None,
            value_updates_min=int(min(updates)),value_updates_max=int(max(updates)),comparison_ticks=len(array),
            mean_estimated_value=array[:,0].mean(),mean_realized_return=array[:,1].mean(),
            value_return_correlation=np.corrcoef(array.T)[0,1]))
    metrics.csvwrite(scores/'共同完程配对.csv',match)
    metrics.csvwrite(scores/'实际探索和价值校验.csv',calibration)


if __name__=='__main__':analyze()

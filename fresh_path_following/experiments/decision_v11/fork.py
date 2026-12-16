"""Simulation-side causal intervention. Never used for controller selection."""
from pathlib import Path
import json
H=Path(__file__).resolve().parent
p=(H/'trial11.m').read_text().replace('trial11(','fork11(')
p=p.replace('for tick=1:n','forkPoint=Inf;\nfor tick=1:n')
p=p.replace('st.mid=mid;','''% At the same spatial gate for every hard, soft and wave trip, keep
        % replanning steering but do not increase common drive for five steps.
        if isinf(forkPoint) && station>=gates(3,4)-5.5,forkPoint=j;end
        if j>=forkPoint && j<forkPoint+5,mid=min(st.mid,mid);end
        st.mid=mid;''').replace("'trajectory.mat'),'checks'","'trajectory.mat'),'forkPoint','checks'")
assert 'forkPoint=j' in p
(H/'fork11.m').write_text(p)
b=(H/'batch11.m').read_text().replace('batch11(','forkbatch(').replace('trial11(t,folder)','fork11(t,folder)').replace("'runs',t.cohort","'runs','intervention',t.cohort")
(H/'forkbatch.m').write_text(b)
(H/'fork.sh').write_text((H/'launch.sh').read_text().replace('batch11(','forkbatch('))
jobs=[q for q in json.loads((H/'main.json').read_text()) if q['mode']=='joint' and q['cohort'] in ('wave','hard','soft')]
assert len(jobs)==36
(H/'fork.json').write_text(json.dumps(jobs,indent=1)+'\n')

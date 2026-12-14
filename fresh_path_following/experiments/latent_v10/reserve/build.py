from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data10 import *
from challenge import gradient
from lock10 import schedule
def build():
    s=(H/'diagnostic/+joint10/Policy.m').read_text()
    s=s.replace('        intervention="trust"\n        switches=0\n','').replace('                if self.intervention=="slow",refs(:)=1.8;end\n','')
    s=s.replace('                    if self.intervention=="joint"','                    if self.variant9=="reserve"')
    s=s.replace('                        self.variant9="trust";','                        self.variant9="reserve";')
    s=s.replace('trust10.geometry','reserve10.geometry').replace('winner;initial=u;','winner;')
    s=s.replace('assert(self.variant9=="trust")','assert(self.variant9=="reserve")')
    s='\n'.join(l for l in s.split('\n') if 'self.intervention' not in l and 'self.switches' not in l)
    put('reserve/+reserve10/Policy.m',s)
    s=(H/'followup/+trust10/geometry.m').read_text()
    s=once(s,"    best=counterfactual_v2.Controller.limit(z(1),last);","""    % Evaluate the same conditional steering plan one tick late, preserving
    % the shared first command. This stress calculation changes speed selection only.
    if numel(z)==2*n-1
        lag=[last;z(1:n-1);z(1);z(n+1:end-1)];
    else
        lag=[last;z(1:end-1)];
    end
    lagCost=lag'*H*lag+2*f'*lag+w*c1+(1-w)*c2;
    loss=max(loss,lagCost);
    best=counterfactual_v2.Controller.limit(z(1),last);""")
    put('reserve/+reserve10/geometry.m',s)
    s=(H/'followup/trialtrust.m').read_text().replace('trialtrust(','trialreserve(').replace('trust10.Policy','reserve10.Policy')
    put('reserve/trialreserve.m',s)
    s=(H/'followup/batchtrust.m').read_text().replace('batchtrust(','batchreserve(').replace("addpath(fullfile(here,'followup'));","addpath(fullfile(here,'followup'),fullfile(here,'diagnostic'),fullfile(here,'reserve'));")
    s=s.replace("strcmp(manifest,'confirm'),exam8(project,here,manifest);","strcmp(manifest,'hardtest'),exam8(project,here,manifest);examload(project,here,manifest);")
    s=s.replace("if strcmp(t.mode,'trust'),trialtrust(t,folder);","if strcmp(t.mode,'reserve'),trialreserve(t,folder);elseif strcmp(t.mode,'trust'),trialtrust(t,folder);")
    put('reserve/batchreserve.m',s)
    routes=[next(j for j in range(18500000+i*150000,18650000+i*150000) if abs(np.sin(j*.0097)-z)<.01 and gradient(j)>.09) for i,z in enumerate([-.95,-.37,.37,.95])]
    schedule('hardtest',routes,[2683019,2712287,2740187],['AHA','ABA'],['direct','trust','reserve'])
    for k in ['confirm','sharp','long','mirror']:
        name='safe'+k
        writejobs(name,[dict(q,source=k,cohort=name,mode='reserve') for q in jobs(k) if q['mode']=='deep' and q['pattern'] in ['AHA','ABA','ABABABABABA']])
    paths=[*(H/'reserve').rglob('*.m'),H/'reserve/build.py',H/'reserve/protocol.md',H/'followup/frozen.json',H/'diagnostic/+joint10/Policy.m',H/'hardtest.json',*H.glob('safe*.json')]
    d={str(p.relative_to(H)):sha(p) for p in sorted(paths)}
    if '--create' in sys.argv:
        assert not (H/'runs/hardtest').exists() and not list((H/'runs').glob('safe*'))
        with (H/'reserve/frozen.json').open('x') as f:json.dump(d,f,indent=2)
    assert d==read(H/'reserve/frozen.json')
    print('Verified speed-selection design',routes)
if __name__=='__main__':build()

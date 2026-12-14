from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data10 import *
from challenge import gradient
from lock10 import schedule
def build():
    s=(H/'reserve/+reserve10/Policy.m').read_text().replace('reserve10.geometry','recover10.geometry').replace('"reserve"','"recover"').replace('case "recover"','case "reserve"')
    put('recovery/+recover10/Policy.m',s)
    s=(H/'reserve/+reserve10/geometry.m').read_text()
    s=s[:s.index('    % Evaluate the same')]+"""    % Each column delays exactly one move. A nominally rate-feasible
    % plan is recovered by clipping to the cone from the held command.
    % The first action of the two branches remains identical.
    a1=catchup(z(1:n),last);
    if numel(z)==2*n-1
        a2=catchup(z(ix),last);lag=[a1;a2(2:end,:)];
    else
        lag=a1;
    end
    assert(max(abs(A*lag-q),[],'all')<=.105002)
    stress=sum(lag.*(H*lag),1)+2*f'*lag+w*c1+(1-w)*c2;
    loss=max([loss,stress]);
"""+s[s.index('    best=counterfactual'):]
    s+="""
function holds=catchup(plan,last)
n=numel(plan);d=(1:n)'-(1:n);
root=[last;plan(1:end-1)]';span=max(0,d)*.105;
holds=min(root+span,max(root-span,plan));
holds=tril(holds)+triu(repmat(plan,1,n),1);
end
"""
    put('recovery/+recover10/geometry.m',s)
    s=(H/'reserve/trialreserve.m').read_text().replace('trialreserve(','trialrecover(').replace('reserve10.Policy','recover10.Policy')
    put('recovery/trialrecover.m',s)
    s=(H/'reserve/batchreserve.m').read_text().replace('batchreserve(','batchrecover(').replace("'hardtest'","'retest'")
    s=s.replace("if strcmp(t.mode,'reserve'),trialreserve(t,folder);","if strcmp(t.mode,'recover'),trialrecover(t,folder);elseif strcmp(t.mode,'reserve'),trialreserve(t,folder);")
    put('recovery/batchrecover.m',s)
    routes=[next(j for j in range(19800000+i*150000,19950000+i*150000) if abs(np.sin(j*.0097)-z)<.01 and gradient(j)>.09) for i,z in enumerate([-.95,-.37,.37,.95])]
    schedule('retest',routes,[2938007,2967233,2994401],['AHA','ABA'],['direct','trust','reserve','recover'])
    for k in ['hardtest','long','mirror']:
        name='redo'+k
        writejobs(name,[dict(q,source=k,cohort=name,mode='recover') for q in jobs(k) if q['mode']=='direct' and q['pattern'] in ['AHA','ABA','ABABABABABA']])
    paths=[*(H/'recovery').rglob('*.m'),H/'recovery/build.py',H/'recovery/protocol.md',H/'reserve/frozen.json',H/'retest.json',*H.glob('redo*.json')]
    d={str(f.relative_to(H)):sha(f) for f in sorted(paths)}
    if '--create' in sys.argv:
        assert not (H/'runs/retest').exists() and not list((H/'runs').glob('redo*'))
        with (H/'recovery/frozen.json').open('x') as f:json.dump(d,f,indent=2)
    assert d==read(H/'recovery/frozen.json')
    print('Verified recovery design',routes)
if __name__=='__main__':build()

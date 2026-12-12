"""Read-only check of locked inputs, raw MATLAB records and the result snapshot."""
import csv, sys
from study import HERE, Path, jobs, folder, json, verify, sha

def require(ok,msg):
    if not ok:raise RuntimeError(str(msg))
def read(stem):
    with (HERE/'summary'/(stem+'.csv')).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def main(project):
    verify(project)
    lock=json.loads((HERE/'result_sha256.json').read_text())
    for name,digest in lock.items():
        require(sha(HERE/name)==digest,name)
    print(f'Analysis & report SHA-256 checks passed for {len(lock)} files.')
    for stem,expected in [('evidence_index',192),('historical_index',12)]:
        rows=read(stem);require(len(rows)==expected,stem)
        if expected==192:
            require({r['trace'] for r in rows}=={str((folder(j)/'trajectory.mat').relative_to(HERE)) for j in jobs()},'schedule')
        for row in rows:
            for f,h in [('trace','sha256'),('outcome','outcome_sha256')]:
                name=(HERE if expected==192 else project/'experiments'/'normal_measurement_v2')/row[f]
                name=name.resolve()
                require(sha(name)==row[h],name)
        print(f'{stem}: verified {len(rows)} MAT and {len(rows)} JSON files.')
    for k,n in [('cases',192),('turns',1152),('shocks',384),('shock_curves',1488),('withdrawals',360),('withdrawal_curves',6120),('fifth_turn',96)]:
        require(len(read(k))==n,k)
    print('PASS')
if __name__=='__main__':main(Path(sys.argv[1] if len(sys.argv)>1 else HERE.parents[1]).expanduser().resolve())

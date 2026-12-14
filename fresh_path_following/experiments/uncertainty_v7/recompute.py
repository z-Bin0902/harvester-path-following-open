"""Score the archive in a fresh directory or simulate new trajectories there."""
import shutil,tempfile,subprocess,sys,os
from pathlib import Path
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1]))
def main(simulate=False):
    target=Path(tempfile.mkdtemp(prefix='harvest_uncertainty_'))/H.name
    shutil.copytree(H,target,ignore=shutil.ignore_patterns('__pycache__','runs','summary','figures','*.html','results_sha256.json'))
    print('Output',target,flush=True)
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):subprocess.run(args,env=env,cwd=target,check=True)
    def py(n,*args):run(sys.executable,'-B',n+'.py',*args)
    for f in ['build7','dev7','forkbuild','balance/branchbuild','lock7','slip/lock71']:py(f)
    if simulate:
        setup="p=getenv('P');h=pwd;addpath(fullfile(h,'balance'),fullfile(h,'slip'));"
        first=''.join(f"batch7(p,h,'{k}',1,1);" for k in ['fork','dev','tune','longrun','test'])
        second="replay7(p,h,1,1);batch71(p,h,'repeat',1,1);batch71(p,h,'extra',1,1);"
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',setup+first+second)
    else:(target/'runs').symlink_to(H/'runs',target_is_directory=True)
    for f in ['forks','results7','assess','matched','balance/compare','flow7','exams7','book7','inventory']:py(f)
    if not simulate:
        names=lambda root:{f.name for f in (root/'summary').glob('*.csv')}
        missing=names(H)^names(target)
        different=[n for n in names(H)&names(target) if (H/'summary'/n).read_bytes()!=(target/'summary'/n).read_bytes()]
        print('Rebuilt tables',len(names(target)),'unmatched',sorted(missing),'different',sorted(different),flush=True)
        assert not missing and not different
    py('plots7')
if __name__=='__main__':main('--simulate' in sys.argv)

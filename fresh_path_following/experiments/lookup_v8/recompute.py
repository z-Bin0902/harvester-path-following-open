"""Rebuild in an independent temporary folder. The archive stays read-only."""
from pathlib import Path
import shutil,sys,os,tempfile,subprocess
from concurrent.futures import ThreadPoolExecutor
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1])).resolve()
def main(simulate=False):
    target=Path(tempfile.mkdtemp(prefix='harvest_lookup_'))/H.name
    shutil.copytree(H,target,ignore=shutil.ignore_patterns('__pycache__','runs','summary','figures','*.html','results_sha256.json'))
    print('Output',target,flush=True)
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):subprocess.run(args,env=env,cwd=target,check=True)
    def py(n,*args):run(sys.executable,'-B',n+'.py',*args)
    for f in ['build8','lock8','contrast/build','speed/study81','review_plan']:py(f)
    if simulate:
        setup="p=getenv('P');h=pwd;addpath(fullfile(h,'contrast'),fullfile(h,'speed'));"
        first=''.join(f"batch8(p,h,'{k}',1,1);" for k in ['dev','cycles','test','long','mirror','stress'])
        match="replay8(p,h,'long',1,1);replay8(p,h,'mirror',1,1);velocity8(p,h);"
        second=''.join(f"batch81(p,h,'{k}',1,1);" for k in ['follow','confirm','reversed','review'])
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',setup+first+match+second)
    else:(target/'runs').symlink_to(H/'runs',target_is_directory=True)
    def score(k):
        py('results8',k)
        if k not in ['dev','cycles']:py('late8',k)
        if k in ['test','follow','long','mirror','confirm','reversed']:py('assay8',k)
    with ThreadPoolExecutor(max_workers=4) as pool:
        tasks=[pool.submit(score,k) for k in ['long','test','follow','mirror','confirm','reversed','stress','dev','cycles']]
        tasks.extend(pool.submit(py,'branches8',k) for k in ['long','mirror','confirm','reversed'])
        tasks.extend(pool.submit(py,f) for f in ['match8','speeds8','inventory'])
        for task in tasks:task.result()
    py('tables8');py('review8');py('lag8');py('repeat8')
    if not simulate:
        names=lambda root:{f.name for f in (root/'summary').glob('*.csv')}
        missing=names(H)^names(target)
        different=[n for n in names(H)&names(target) if (H/'summary'/n).read_bytes()!=(target/'summary'/n).read_bytes()]
        print('Rebuilt tables',len(names(target)),'unmatched',sorted(missing),'different',sorted(different),flush=True)
        assert not missing and not different
    py('plots8')
if __name__=='__main__':main('--simulate' in sys.argv)

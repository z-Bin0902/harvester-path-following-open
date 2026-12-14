"""Rebuild in an independent temporary folder. The archive stays read-only."""
from pathlib import Path
import shutil,sys,os,tempfile,subprocess
from concurrent.futures import ThreadPoolExecutor
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1])).resolve()
def main(simulate=False):
    target=Path(tempfile.mkdtemp(prefix='harvest_consistency_'))/H.name
    shutil.copytree(H,target,ignore=shutil.ignore_patterns('__pycache__','runs','summary','figures','*.html','results_sha256.json'))
    print('Output',target,flush=True)
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):subprocess.run(args,env=env,cwd=target,check=True)
    def py(n,*args):run(sys.executable,'-B',n+'.py',*args)

    for f in ['prefix_plan','dev9','build9','adapt9','lock9','exitbuild','splitbuild']:py(f)
    if simulate:
        setup="p=getenv('P');h=pwd;addpath(fullfile(h,'contrast'));prefix9(p,h);"
        first=''.join(f"batch9(p,h,'{k}',1,1);" for k in ['fork','dev'])
        second=''.join(f"suite9(p,h,'{k}',1,1);" for k in ['short','mirror','long','stress'])
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',setup+first+second+"exitbatch9(p,h,'exits',1,1);force9(p,h);splitbatch9(p,h,'split',1,1);")
    else:(target/'runs').symlink_to(H/'runs',target_is_directory=True)
    def score(k):
        py('score9',k)
        if k in ['long','mirror','short']:py('exam9',k)
    with ThreadPoolExecutor(max_workers=4) as pool:
        tasks=[pool.submit(score,k) for k in ['long','mirror','short','stress','dev']]
        tasks.extend(pool.submit(py,f) for f in ['screen9','first9','warning9','split9','response9','fork9','inventory'])
        for task in tasks:task.result()
    py('tables9');py('exits9')
    if not simulate:
        names=lambda root:{f.name for f in (root/'summary').glob('*.csv')}
        missing=names(H)^names(target)
        different=[n for n in names(H)&names(target) if (H/'summary'/n).read_bytes()!=(target/'summary'/n).read_bytes()]
        print('Rebuilt tables',len(names(target)),'unmatched',sorted(missing),'different',sorted(different),flush=True)
        assert not missing and not different
    py('plots9')
if __name__=='__main__':main('--simulate' in sys.argv)

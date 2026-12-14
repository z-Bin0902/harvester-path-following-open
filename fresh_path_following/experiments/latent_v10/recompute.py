"""Rebuild into a fresh directory. Run without -O and keep the archived trials read-only."""
from pathlib import Path
import shutil,sys,os,tempfile,subprocess
from concurrent.futures import ThreadPoolExecutor
from tables10 import H,P,ALL,PRIMARY,PLUS,LATE,FINAL
def main(simulate=False):
    if not __debug__:raise RuntimeError('Do not use -O')
    root=Path(tempfile.mkdtemp(prefix='harvest_latent_'))/H.name
    shutil.copytree(H,root,ignore=shutil.ignore_patterns('__pycache__','runs','summary','figures','*.html','results_sha256.json','plusstress.json'))
    print('Output',root,flush=True)
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',VECLIB_MAXIMUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
    def run(*args):subprocess.run(args,cwd=root,env=env,check=True)
    def py(name,*args):run(sys.executable,'-B',name+'.py',*args)
    for name in ['dev10','build10','build_observer','build_horizon','adapt10','lock10','challenge','followup/build','stress10','branchbuild','reserve/build','recovery/build']:py(name)
    if simulate:
        setup="p=getenv('P');h=pwd;addpath(fullfile(h,'recovery'),fullfile(h,'diagnostic'),fullfile(h,'followup'),fullfile(h,'reserve'));"
        cmd="batch10(p,h,'dev',1,1);batchobs(p,h,'refine',1,1);"
        cmd+=''.join("batchwide(p,h,'%s',1,1);"%k for k in ['span']+[x for x in PRIMARY if x!='confirm'])
        cmd+=''.join("batchtrust(p,h,'%s',1,1);"%k for k in ['confirm']+PLUS)
        cmd+=''.join("batchreserve(p,h,'%s',1,1);"%k for k in LATE)
        cmd+=''.join("batchrecover(p,h,'%s',1,1);"%k for k in FINAL)
        cmd+="examload(p,h,'load');examload(p,h,'confirm');drive10(p,h);batchcompare(p,h,1,1);"
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',setup+cmd)
    else:(root/'runs').symlink_to(H/'runs',target_is_directory=True)
    def score(k):py('score10',k)
    with ThreadPoolExecutor(max_workers=4) as pool:
        tasks=[pool.submit(py,x) for x in ['exam10','response10','branches10','inventory']]
        tasks.extend(pool.submit(score,k) for k in ALL)
        for t in tasks:t.result()
    for name in ['support10','tables10','cost10','plots10']:py(name)
    if not simulate:
        names=lambda f:{a.name for a in (f/'summary').glob('*.csv')}
        missing=names(H)^names(root)
        different=[k for k in sorted(names(H)&names(root)) if (H/'summary'/k).read_bytes()!=(root/'summary'/k).read_bytes()]
        print('Regenerated',len(names(root)),'tables. Missing',missing,'changed',different)
        for k in different:
            import pandas as pd
            pd.testing.assert_frame_equal(pd.read_csv(H/'summary'/k),pd.read_csv(root/'summary'/k),rtol=1e-8,atol=1e-7)
        assert not missing
if __name__=='__main__':main('--simulate' in sys.argv)

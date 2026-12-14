"""Only create new temporary results. Never overwrite archived data."""
import shutil,subprocess,tempfile,os,sys
from pathlib import Path
from check import check,ROOT,P
def main(simulate=False):
    check(not simulate)
    dest=Path(tempfile.mkdtemp(prefix='harvest_memory_check_'))/'memory_v5'
    shutil.copytree(ROOT,dest,ignore=shutil.ignore_patterns('__pycache__','runs','summary','figures'))
    print('Output',dest,flush=True)
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):subprocess.run(args,env=env,cwd=dest,check=True)
    def py(script,*args):run(sys.executable,'-B',script+'.py',*args)
    py('plan');run(sys.executable,'-B','-c','from plan import extend;extend()')
    for f in ['holdout','build','extended/plan_long','diagnostics/make','diagnostics/make_repeat','diagnostics/make_exit','register']:py(f)
    if simulate:
        init="p=getenv('P');h=pwd;addpath(fullfile(h,'extended'),fullfile(h,'diagnostics'));"
        batches=[f"memory_batch(p,h,'{f}.json',1,1);" for f in ['pilot','design','reverse','test']]
        more="exam(p,h);fork_batch(p,h,1,1);long_exam(p,h);long_batch(p,h,'extended/schedule.json',1,1);repeat_batch(p,h,1,1);exit_batch(p,h,1,1);"
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',init+''.join(batches)+more)
    else:(dest/'runs').symlink_to(ROOT/'runs',target_is_directory=True)
    for f in ['scoring','aggregate','retention','diagnostics/score_fork','extended/score_long','diagnostics/split','diagnostics/score_repeat']:py(f)
    py('diagnostics/score_repeat','--exit')
    py('diagnostics/reversal');py('diagnostics/forecast')
    for f in ['plots','inventory']:py(f)
    if not simulate:
        csvs=sorted((ROOT/'summary').glob('*.csv'))
        for f in csvs:
            if f.read_bytes()!=(dest/'summary'/f.name).read_bytes():raise ValueError(f.name)
        print('PASS identical CSV tables',len(csvs))
if __name__=='__main__':main('--simulate' in sys.argv)

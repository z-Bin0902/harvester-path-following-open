"""Rebuild all CSVs into a separate directory. No archive changes."""
import shutil,tempfile,subprocess,sys,os
from pathlib import Path
from check import check,ROOT,P
def main(simulate=False):
    check(not simulate)
    rebuild(simulate)
def rebuild(simulate=False):
    dest=Path(tempfile.mkdtemp(prefix='harvest_action_check_'))/'action_v6'
    shutil.copytree(ROOT,dest,ignore=shutil.ignore_patterns('__pycache__','runs','summary','figures'))
    print('Output',dest,flush=True)
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):subprocess.run(args,env=env,cwd=dest,check=True)
    def py(script,*args):run(sys.executable,'-B',script+'.py',*args)
    for f in ['build6','matrix','forkbuild','transfer/lock','speed/study_speed']:py(f)
    if simulate:
        init="p=getenv('P');h=pwd;addpath(fullfile(h,'transfer'),fullfile(h,'speed'),fullfile(h,'diagnostics'));"
        batches=[f"action_batch(p,h,'{f}.json',1,1);" for f in ['pilot','drive','design','adapt','test','longrun','recheck']]
        other="action_exam(p,h);branch_batch(p,h,1,1);probe_batch(p,h,1,1);transfer_batch(p,h,1,1);speed_exam(p,h);continued_exam(p,h);"
        timing=[f"speed_batch(p,h,'speed/{f}.json',1,1);" for f in ['timing','continued','speedtest']]
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',init+''.join(batches)+other+''.join(timing))
    else:(dest/'runs').symlink_to(ROOT/'runs',target_is_directory=True)
    for f in ['results','branches','predict6','risk6','confirm6','diagnose6','speed_score','aggregate6','recovery','plots6','inventory']:py(f)
    if not simulate:
        files=sorted((ROOT/'summary').glob('*.csv'))
        assert len(files)==len(list((dest/'summary').glob('*.csv')))
        diff=[f.name for f in files if f.read_bytes()!=(dest/'summary'/f.name).read_bytes()]
        assert not diff,diff
        print('PASS identical CSV tables',len(files),flush=True)
if __name__=='__main__':main('--simulate' in sys.argv)

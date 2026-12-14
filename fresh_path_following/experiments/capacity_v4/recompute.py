"""Recalculate in scratch space. No writes into the existing study or raw folders."""
import os,sys,shutil,subprocess,tempfile
from pathlib import Path
from check import check,ROOT,P
def main(simulate):
    check(not simulate)
    work=Path(tempfile.mkdtemp(prefix='harvest_recompute_'))/'capacity_v4'
    print('Output',work,flush=True)
    shutil.copytree(ROOT,work,ignore=shutil.ignore_patterns('runs','summary','figures','__pycache__'))
    env=dict(os.environ,P=str(P),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):subprocess.run(args,cwd=work,env=env,check=True)
    def py(name):run(sys.executable,'-B',name+'.py')
    for name in ['design','geometry_design','servo_design','holdout_design','main_build','branch_build','geometry_build',
                 'servo_build','experience_build','diagnostics/make_probe','diagnostics/make_turn','lock']:py(name)
    if simulate:
        begin="p=getenv('P');h=pwd;addpath(fullfile(h,'diagnostics'));"
        cmds=['branches(p,h);']+[f"capacity_batch(p,h,'{b}.json',1,1);" for b in ['development','geometry','servo','holdout']]
        cmds+=["experience(p,h,'old');experience(p,h,'test');","confirm(p,h);isolate(p,h,1,1);"]
        run(os.environ.get('MATLAB_BIN','matlab'),'-singleCompThread','-batch',begin+''.join(cmds))
    else:
        (work/'runs').symlink_to(ROOT/'runs',target_is_directory=True)
    for name in ['evaluate','aggregate','response_check','probes','score_experience','diagnostics/score_load',
                 'diagnostics/score_turn','diagnostics/information','plots','inventory']:py(name)
    if not simulate:
        files=sorted((ROOT/'summary').glob('*.csv'))
        for f in files:
            other=work/'summary'/f.name
            if other.read_bytes()!=f.read_bytes():raise ValueError('Compare package versions and '+str(other))
        print('PASS identical CSV tables',len(files))
    print('Recomputed',work)
if __name__=='__main__':main('--simulate' in sys.argv)

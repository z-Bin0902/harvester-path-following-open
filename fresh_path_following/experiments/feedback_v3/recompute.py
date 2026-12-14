"""Recompute in a new scratch directory. Source trajectories and delivered tables remain read-only."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from check import HERE,verify
from freeze_inputs import BATCHES

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--simulate',action='store_true',help='Regenerate V3 runs and replications with MATLAB')
    cli.add_argument('--project',type=Path,default=os.getenv('HARVESTER_PROJECT',HERE.parents[1]))
    args=cli.parse_args()
    project=args.project.resolve()
    verify(project,raw=not args.simulate)
    work=Path(tempfile.mkdtemp(prefix='feedback_v3_'))/'feedback_v3'
    print('Reproduction directory',work,flush=True)
    shutil.copytree(HERE,work,ignore=shutil.ignore_patterns('runs','summary','figures','__pycache__'))
    env=dict(os.environ,HARVESTER_PROJECT=str(project),PYTHONDONTWRITEBYTECODE='1')
    def run(*args):
        subprocess.run(args,cwd=work,check=True,env=env)
    def py(script,*opts):
        run(sys.executable,'-B',script,*opts)
    py('design.py')
    py('freeze_inputs.py',str(project))
    py('diagnostics/build.py')
    if args.simulate:
        matlab=os.getenv('MATLAB_BIN','matlab')
        cmd="p=getenv('HARVESTER_PROJECT');h=pwd;addpath(fullfile(h,'diagnostics'));"
        cmd+=''.join(f"feedback_batch(p,h,'{name}.json',1,1);" for name in BATCHES)
        cmd+='intervene(p,h,1,1);reproduce(p,h,1,1);'
        run(matlab,'-singleCompThread','-batch',cmd)
    else:
        (work/'runs').symlink_to(HERE/'runs',target_is_directory=True)
    for name in ('evaluate','aggregate','diagnose','diagnostics/score_interventions','diagnostics/check_replays','plots'):
        py(name+'.py')
    n=0
    if not args.simulate:
        for delivered in sorted((HERE/'summary').glob('*.csv')):
            actual=work/'summary'/delivered.name
            if actual.read_bytes()!=delivered.read_bytes():
                raise ValueError(f'Recomputed CSV differs. Compare package versions and {actual}.')
            n+=1
        print('PASS identical CSV tables',n)
    print('Tables and figures in',work)
if __name__=='__main__':main()

"""Live longitudinal forecasting, developed before the common four-road holdout is run."""
import importlib.util
import itertools
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('continual_driver',HERE.parent/'study.py')
base=importlib.util.module_from_spec(spec); spec.loader.exec_module(base)
PRIMARY=base.OUT
OUT=PRIMARY/'forecast';base.OUT=OUT
pool=base.pool;fleet=base.fleet


def register():
    p=pool.read(PRIMARY/'protocol.json')
    p['candidates']=[dict(algorithm='forecast',ru=r,weight=w,arc_weight=aw,spread=sd,preview=28,forgetting=.999)
          for r,w in [(10.,2.),(70.,8.)] for aw,sd in [(0.,0.),(2.,0.),(2.,.09)]]
    p['forecast']='Speed differences are fitted to eight measured velocity lags from 0 to 5 s with target 2 m/s, ridge .01, forgetting .998. A three-parameter actuator regression includes the previous issued command. Stage cost may upweight high curvature and an envelope of possible speeds. All fitted coefficients and sufficient statistics persist. Foresee at most 5.6 s of the public reference. Development and validation are separate and never transfer their fitted policies. Formal roads are shared with the two other methods for a paired comparison.'
    p['forecast_sources']={f.name:base.hashfile(f) for f in (HERE/'forecast_model.hpp',HERE/'ForecastOmega.m',HERE.parent/'ContinuingOmega.m',HERE.parent/'bounded_rollout.cpp')}
    pool.immutable(OUT/'protocol.json',p)
    return p


def prepare():
    run=OUT/'runtime';run.mkdir(parents=True,exist_ok=True);register()
    for name in ('fast_native_runner.m','fast_native_sfun.m','continual_case.m','continual_worker.m'):
        s=(PRIMARY/'runtime'/name).read_text()
        if name=='continual_case.m':
            s=s.replace('learner=ContinuingOmega(', 'learner=ForecastOmega(')
            s=s.replace('diagnostics=learner.diagnostics','futureSpeed=learner.nextSpeed(1:n,:); diagnostics=learner.diagnostics')
            s=s.replace("'sequences','matrices'","'sequences','futureSpeed','matrices'")
        if name=='continual_worker.m':
            s=s.replace("addpath(fullfile(root,'tests','continual_omega'),", "addpath(fullfile(root,'tests','continual_omega','forecast'),fullfile(root,'tests','continual_omega'),")
        base.put(run/name,s)
    # The optimizer and deterministic random bank are shared verbatim with the 4 s model.
    common=(HERE.parent/'bounded_rollout.cpp').read_text().split('extern "C" void mexFunction')[0]
    assert common.count('void improve(const Model& model')==1 and common.count('int H=20,')==1
    common=common.replace('int H=20,','int H=28,').replace('void improve(const Model& model','template<class Dynamics> void improve(const Dynamics& model')
    src=run/'forecast_rollout.cpp';base.put(src,common+(HERE/'forecast_model.hpp').read_text())
    mex=run/'forecast_rollout.mexmaca64'
    if not mex.exists() or src.stat().st_mtime>mex.stat().st_mtime:
        app='/Applications/MATLAB_R2026b.app'
        subprocess.run(['c++','-std=c++17','-O3','-fPIC','-bundle','-DMATLAB_MEX_FILE','-I'+app+'/extern/include',
                        str(src),'-L'+app+'/bin/maca64','-lmex','-lmx','-o',str(mex)],check=True)


if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='prepare':prepare()
    elif mode=='serve':fleet.serve(4,study=OUT,code=OUT/'runtime',entry='continual_worker',prepare=prepare)
    elif mode=='stop':fleet.halt(OUT)
    elif mode=='development':base.development(register())
    elif mode=='train':base.continuing(register(),('forecast',))
    elif mode=='confirm':base.confirmation(register(),[('forecast',['s00','s02','s06','s20','s60','online'])])
    else:raise SystemExit('unknown phase')

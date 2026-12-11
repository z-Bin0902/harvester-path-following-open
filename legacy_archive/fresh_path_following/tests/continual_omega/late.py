"""Keep the last (possibly degraded) checkpoint and continue learning on the confirmation roads."""
import importlib.util
import itertools
import sys
from pathlib import Path

spec=importlib.util.spec_from_file_location('continual_driver',Path(__file__).with_name('study.py'))
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
name=sys.argv[1]; mode=sys.argv[2]
if name in ('forecast','boot'):
    base.OUT=base.OUT/('forecast' if name=='forecast' else 'early_probe')
plan=base.pool.read(base.OUT/'protocol.json')
base.pool.immutable(base.OUT/'last_online_design.json',dict(design='Evaluate the final cumulative checkpoint with learning enabled throughout each untouched confirmation road. Compare with the earlier validation-selected checkpoint with the same further learning budget. No test-time transitions leave the test drive.'))
if mode=='run':
    cp=base.pool.read(base.OUT/'checkpoints.json')
    names=('previous','bounded') if name=='first' else (name,)
    tasks=[]
    for method in names:
        last=cp['validation'][method][-1]['label']
        for sc,seed in itertools.product(plan['holdout'],plan['seeds']):
            tasks.append(base.job(base.OUT/'runs/transfer_late'/method/'online'/sc['id']/str(seed),'transfer_late',
                           base.config(method),seed,sc,base.checkpoint(method,seed,last)))
    base.pool.batch(tasks,base.fleet.workers(base.OUT))

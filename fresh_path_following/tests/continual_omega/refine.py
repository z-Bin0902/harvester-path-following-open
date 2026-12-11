"""Preregister and run the intermediate 4 s checkpoint once for each velocity learner."""
import importlib.util
import itertools
import sys
from pathlib import Path

code=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('continual_driver',code/'study.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)


def run(name,mode):
    folder='forecast' if name=='forecast' else 'early_probe'
    base.OUT=base.OUT/folder; p=base.pool.read(base.OUT/'protocol.json')
    record=dict(label='step20',time_s=4,physical_transitions=20,methods=['forecast','boot'],
           design='Compare the intermediate physical time of 4 s between the registered 2 s and 6 s checkpoints. Reconstruct the original policy from its recorded first 4 s, verifying the original actions. Test it frozen on validation and confirmation, plus train-from-zero for 4 s on each confirmation road. Keep this audit separate from primary checkpoint selection.')
    base.pool.immutable(base.OUT/'four_second_design.json',record)
    if mode=='register':return
    workers=base.fleet.workers(base.OUT)
    base.evaluation(p,name,'step20','refinement_validation',workers)
    base.evaluation(p,name,'step20','refinement_confirmation',workers)
    tasks=[base.job(base.OUT/'runs/cold'/name/'s04'/scene['id']/str(seed),'cold',base.config(name),seed,scene,budget=4)
           for scene,seed in itertools.product(p['holdout'],p['seeds'])]
    base.pool.batch(tasks,workers)


if __name__=='__main__':run(sys.argv[1],sys.argv[2])

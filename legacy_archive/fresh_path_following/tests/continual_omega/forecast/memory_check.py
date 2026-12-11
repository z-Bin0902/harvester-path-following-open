"""Matched test of old information weight when a continuously trained controller changes vehicle."""
import itertools
import sys
from pathlib import Path
import repeat

base=repeat.base;pool=base.pool;OUT=repeat.OUT;FORECAST=repeat.forecast.OUT


def design():
    return dict(design='Before looking at this block, compare the exact same last velocity-forecast policy after eight four-Omega missions. On the next vehicle multiply all sufficient-statistic Gram and right-hand-side matrices by the same positive factor, retaining the existing estimates, active policy, exposure and version. Set past effective mass to 30 transitions using the intercept weight. Both arms receive the same sensors, no new probe and no reset of fitted parameters. Compare 20 s of new learning and full online learning on the four second-block routes.',
         reference_transitions=30,source='route08',seeds=pool.read(FORECAST/'protocol.json')['seeds'])


def run():
    p=pool.read(OUT/'protocol.json'); cfg=p['fixed_policy']; tasks=[]
    for sc,seed,rule,limit in itertools.product(p['holdout'],design()['seeds'],['as_trained','discount'],[20,1e6]):
        cp=FORECAST/'runs/train/forecast'/str(seed)/'route08/checkpoint.mat' if rule=='as_trained' else OUT/'memory/priors'/str(seed)/'reweighted.mat'
        label='s20' if limit==20 else 'online'
        tasks.append(base.job(OUT/'memory/runs'/rule/label/sc['id']/str(seed),'memory',cfg,seed,sc,cp,budget=limit))
    pool.batch(tasks,base.fleet.workers(OUT))


if __name__=='__main__':
    pool.immutable(OUT/'memory/design.json',design())
    if sys.argv[1]=='run':run()

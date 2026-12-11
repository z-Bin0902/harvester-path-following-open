"""Recalculate development and training returns from the scored closed-loop runs."""
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[2]
TRAIN = ROOT/'results/symmetric_rl_90/training'


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def objective(rows):
    costs=[]
    for s in rows:
        value=1000.
        if s['complete'] and s['safe']:
            value=s['bend_cm']+.32*s['straight_cm']+.018*s['initial_cm']
        assert math.isclose(value,s['cost'],abs_tol=1e-8)
        costs.append(value)
    return .6*mean(costs)+.4*max(costs)


def main():
    plan=read(TRAIN/'protocol.json')
    selection=read(TRAIN/'development_selection.json')
    lock=read(TRAIN/'candidate_lock.json')
    assert digest(TRAIN/'candidate.mat')==lock['candidate_sha256']
    assert digest(TRAIN/'candidate_network.json')==lock['network_sha256']
    assert digest(TRAIN/'protocol.json')==lock['protocol_sha256']
    dev=[]
    observed={}
    for cp in plan['compare_development']:
        name='development_'+cp
        scores=[read(TRAIN/'scores'/f'{name}_{s["id"]}.json') for s in plan['development']]
        value=objective(scores)
        assert math.isclose(value,selection['scores'][cp]['cost'],abs_tol=1e-8)
        observed[cp]=value
        unit=dict(checkpoint=cp,development_cost=value,n=len(scores),
                  completed=sum(int(r['complete']) for r in scores),safe=sum(int(r['safe']) for r in scores))
        for phase in ('initial','straight','bend'):
            values=[r[phase+'_cm'] for r in scores if r['complete']]
            unit['mean_'+phase+'_cm']=mean(values) if values else None
            unit['worst_'+phase+'_cm']=max(values) if values else None
        dev.append(unit)
    winner=min(selection['eligible'],key=lambda k:observed[k])
    assert lock['checkpoint']==winner==selection['winner']
    assert read(TRAIN/'weights'/f'{winner}.json')==read(TRAIN/'candidate_network.json')
    changed=0
    train=[]
    for i in range(1,plan['closed_loop_rounds']+1):
        wave=f'rl{i:02d}'
        stats=read(TRAIN/f'{wave}.json')
        for name,expected in stats['scores'].items():
            values=[read(TRAIN/'scores'/f'{wave}_{name}_{k}.json') for k in expected['cases']]
            assert math.isclose(objective(values),expected['cost'],abs_tol=1e-8)
            train.extend(values)
        changed+=int(stats['changed'])
    assert changed==selection['positive_updates']
    summary=dict(changed_rounds=changed,closed_loop_trials=len(train),
                 training_completed=sum(int(r['complete']) for r in train),
                 training_safe=sum(int(r['safe']) for r in train),development=dev,
                 selected=winner,matched_policy_sha256=lock['candidate_sha256'])
    (TRAIN/'learning_audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (TRAIN/'development_phases.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dev[0]))
        w.writeheader();w.writerows(dev)
    print(json.dumps(summary))


if __name__=='__main__':
    main()

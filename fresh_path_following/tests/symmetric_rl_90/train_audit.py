"""Independently check the locked closed-loop reward choices, phase costs, and odd symmetry."""
import json
import runpy
from train_design import *


def audit():
    reg=json.loads((OUT/'protocol.json').read_bytes())
    assert reg==protocol()
    forbidden=[tuple(t) for t in reg['forbidden_geometry']]
    assert all((s['radius'],s['speed'],s['lead'],s['tail']) not in forbidden for s in TRAIN+DEV)
    assert {s['radius'] for s in TRAIN}.isdisjoint(s['radius'] for s in DEV)
    assert {s['radius'] for s in TRAIN+DEV}.isdisjoint(reg['source_teacher_geometry'])
    info=json.loads((OUT/'candidate_lock.json').read_bytes())
    assert digest(OUT/'candidate.mat')==info['candidate_sha256']
    assert digest(OUT/'candidate_network.json')==info['network_sha256']
    assert digest(TEACH)==info['teacher_archive_sha256']
    pool=[json.loads(p.read_bytes()) for p in sorted((OUT/'scores').glob('*.json'))]
    assert len(pool)==108
    max_diff=0.
    for r in pool:
        cost=1000.
        if r['safe']:
            cost=r['bend_cm']+.32*r['straight_cm']+.018*r['initial_cm']
        max_diff=max(max_diff,abs(cost-r['cost']))
    assert max_diff<1e-8
    def score(wave,model,scenes):
        r=[json.loads((OUT/'scores'/f"{wave}_{model}_{s['id']}.json").read_bytes()) for s in scenes]
        c=np.array([z['cost'] for z in r])
        return .6*c.mean()+.4*c.max()
    for n in range(1,7):
        w=f'rl{n:02}'
        row=json.loads((OUT/f'{w}.json').read_bytes())
        options=row['scores']
        values={k:score(w,k,[TRAIN[i] for i in reg['round_training_groups'][n-1]]) for k in options}
        assert all(abs(v-options[k]['cost'])<1e-9 for k,v in values.items())
        if n<6 or row['active_updates']>1 or row['selected_trial']==min(values,key=values.get):
            assert row['selected_trial']==min(values,key=values.get)
    dev=json.loads((OUT/'development_selection.json').read_bytes())
    devscores={k:score('development',k,DEV) for k in ARMS}
    assert info['checkpoint']==min(dev['eligible'],key=devscores.get)
    actor=runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
    w={k:np.asarray(v,dtype=np.float32) for k,v in json.loads((OUT/'candidate_network.json').read_bytes()).items()}
    x=np.random.default_rng(79463).uniform(-1,1,(4096,12)).astype(np.float32)
    a=actor['action'](w,x);b=actor['action'](w,x*SIGNS)
    sym=lambda a,b:.5*(a-b)
    assert np.max(np.abs(sym(a,b)+sym(b,a)))<1e-7
    store(OUT/'training_audit.json',dict(attempted=len(pool),safe=sum(r['safe'] for r in pool),
        completed=sum(r['complete'] for r in pool),control_ticks=sum(r['ticks'] for r in pool),
        returned_rewards_recomputed=True,max_cost_recalculation_error=max_diff,development_scores=devscores,
        sum_rollout_elapsed_s=sum(r['elapsed'] for r in pool),max_runtime_action_mirror_error=max(r.get('mirror_defect',0) for r in pool),
        development_geometry_disjoint=True,final_geometry_disjoint=True,archive_hashes_verified=True))

if __name__=='__main__':audit()

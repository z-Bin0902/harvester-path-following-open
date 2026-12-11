"""Verify the shared weight identity, exclusion of blind paths, and on-policy coverage."""
from collections import Counter
from pathlib import Path
from shared_plan import OUT, ROOT, SPEEDS, START, WAVES, baseline, digest, immutable, read
from omega_score import write_table


def main():
    p=read(OUT/'protocol.json');lock=read(OUT/'lock.json')
    design=read(OUT/'design_lock.json')
    assert design['protocol_sha256']==lock['protocol_sha256']==digest(OUT/'protocol.json')
    assert all(digest(ROOT/f)==sha for f,sha in p['archive_sha256'].items())
    assert all(digest(ROOT/f)==sha for f,sha in p['native_sources'].items())
    assert digest(START)==p['start_sha256'] and lock['no_test_trajectories_at_freeze']
    groups=[sum(p['bank'],[]),sum(p['ppo'],[]),p['development'],p['test']]
    shapes=[{tuple(c[k] for k in baseline.KEYS) for c in g} for g in groups]
    assert list(map(len,shapes))==[24,120,3,8]
    for i,s in enumerate(shapes):
        for j in range(i):
            assert {round(x[0],4) for x in s}.isdisjoint(round(x[0],4) for x in shapes[j])
            assert {c['seed'] for c in groups[i]}.isdisjoint({c['seed'] for c in groups[j]})
    coverage=[];source_count=Counter();failures=Counter();training_steps=0
    for k in ('search','ppo'):
        score=Counter();valid=Counter()
        for f in sorted((OUT/k).glob('u*/update.json')):
            r=read(f);fs=sorted(f.parent.rglob('request.json'))
            for q in fs:
                spec=read(q);c=spec['scene'];res=read(q.parent/'result.json')
                assert tuple(c[key] for key in baseline.KEYS) in shapes[0 if k=='search' else 1]
                assert res['network_sha256']==spec['network_sha256']==digest(Path(spec['network']))
                assert spec['phase']==('train' if k=='ppo' else 'search')
                assert spec['arm']=='trained' and spec['measure_switches']
                if k=='ppo':assert res['network_sha256']==r['input_hash'] and spec['sigma']>0
                else:assert spec['sigma']==0
                if res.get('native_trajectory') is not False:assert res['force_input_max_error_n']<1e-7
                score[c['speed_mps'],c['wave']]+=1;valid[c['speed_mps'],c['wave']]+=res['safe']
                source_count[k]+=1;failures[k]+=int(not res['safe'])
            if k=='ppo':
                assert len(fs)==6 and sorted(read(fq)['scene']['speed_mps'] for fq in fs)==[.8,1.,1.25,2.,2.,2.]
                if r['input_hash']!=r['output_hash']:training_steps+=1
        for v in SPEEDS:
            for w in WAVES:
                assert score[v,w]>0
                coverage.append(dict(training=k,speed=v,wave=w,drives=score[v,w],clean_full_runs=valid[v,w]))
    assert source_count['ppo']==120
    assert source_count['search']==sum(read(x)['rollouts'] for x in (OUT/'search').glob('u*/update.json'))
    if (OUT/'done.json').exists():
        for d in (OUT/'test').glob('*/*/trained/request.json'):
            j=read(d);assert j['sigma']==0 and j['network_sha256']==lock['selected']['sha256']
    write_table(OUT/'training_coverage.csv',coverage)
    immutable(OUT/'training_audit.json',dict(disjoint_geometry_counts=list(map(len,shapes)),new_radius_at_1e4=True,
        independent_seed_groups=True,rollouts=dict(source_count),not_clean=dict(failures),
        search_accepted_steps=sum(read(x)['winner']!=0 for x in (OUT/'search').glob('u*/update.json')),
        ppo_changed_weight_steps=training_steps,all_ppo_rounds_one_hash=True,
        single_deployed_sha256=lock['selected']['sha256'],additional_imitation_steps=0))

if __name__=='__main__':main()

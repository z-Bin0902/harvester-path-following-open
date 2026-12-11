"""Verify original native logs, then compare both fixed actors on identical paths."""
import argparse
import csv
from pathlib import Path
import time

import numpy as np

from single_weight import MODELS, OUT, POLICIES, ROOT, WAVES, baseline, digest, previous, read, save
from omega_score import COUNTS, audit, network, write_table
from score_fluctuation import PHASES, expected_environment, operational, parse_csv, speed_series, speed_stats
from speed_score import add_middle


def load_table(file):
    with file.open() as fd:
        return [{k:parse_csv(v) for k,v in r.items()} for r in csv.DictReader(fd)]


def old_scores():
    rows={}
    for study in (baseline.OUT,previous.OUT):
        for r in load_table(study/'phase_scores.csv'):
            operational(r)
            rows[r['source']]=r
    return rows


def checked(cell,arm,actor,history):
    c=cell['scene'];archived=cell['archived'][arm]
    f=(ROOT/archived if archived else OUT/'test'/c['level']/c['case_id']/arm)
    if not (f/'result.json').exists():return None
    j=read(f/'request.json')
    study=f.parents[3]
    assert study in (OUT,baseline.OUT,previous.OUT) and j['native'] and j['arm']==f.name
    assert all(c[k]==v for k,v in j['scene'].items() if k!='case_id')
    if not archived or c['wave']!='B':assert j['scene']==c
    manifest={name:digest(f/name) for name in ('result.json','request.json','run.mat') if (f/name).is_file()}
    cache=OUT/'verified'/c['case_id']/(arm+'.json')
    if cache.exists():
        data=read(cache)
        if data['manifest']==manifest and data['protocol_sha256']==digest(OUT/'protocol.json'):
            return data['row']
    nets={f.name:actor} if arm in POLICIES else {}
    r=audit(j['scene'],f.name,nets,study=study,environment_at=lambda t:expected_environment(c,t))
    add_middle(r);operational(r)
    if r['known_diagnostics']:
        tr,v,measured=speed_series(f)
        r.update(speed_stats(tr,v,measured,c['speed_mps']))
    if archived:
        old=history[str(f)]
        assert all(r[k]==old[k] for k in ('completed','safe','termination',*COUNTS))
        for ph in PHASES:
            a=r[ph+'_cm'];b=old[ph+'_cm']
            assert (a is None and b is None) or (a is not None and b is not None and abs(a-b)<1e-7)
    if arm in POLICIES:r['network_sha256']=actor[1]
    r.update(native_arm=f.name,arm=arm,source_id=c['source_id'],wave=c['wave'],condition_id=c['case_id'],
             provenance='archive' if archived else 'new',scheduled_policy=cell['scheduled'])
    save(cache,dict(manifest=manifest,protocol_sha256=digest(OUT/'protocol.json'),row=r))
    return r


def mean(rows):
    return float(np.mean(rows)) if len(rows) else None


def summarize(records):
    by={(r['source_id'],r['wave'],r['arm']):r for r in records}
    assert len(by)==len(records)==384
    stages=[];pairs=[];status=[];fixed_sets=[];per_path=[]
    for speed in baseline.SPEEDS:
        ids=sorted({r['source_id'] for r in records if r['speed']==speed})
        assert len(ids)==8
        route=by[ids[0],'B','low_only']['scheduled_policy']
        for w in WAVES:
            for a in MODELS:
                runs=[by[i,w,a] for i in ids];known=[r for r in runs if r['known_diagnostics']]
                status.append(dict(speed=speed,wave=w,arm=a,n=len(runs),complete=sum(r['completed'] for r in runs),
                       clean=sum(r['safe'] for r in runs),no_diagnostics=len(runs)-len(known),
                       fallback_runs=sum(r['fallback_count']>0 for r in known),**{k:int(sum(r[k] for r in known)) for k in COUNTS}))
        for ph in PHASES:
            key=ph+'_cm'
            stable=[i for i in ids if all(by[i,w,a][key] is not None for w in WAVES for a in MODELS)]
            for w in WAVES:
                def common(arms):
                    return [i for i in ids if all(by[i,w,a][key] is not None for a in arms)]
                both=common(POLICIES);all_four=common(MODELS)
                r=dict(speed=speed,wave=w,phase=ph,n_rl=len(both),n_four=len(all_four),total=len(ids),
                       rl_paths=' '.join(both),four_paths=' '.join(all_four),scheduled_policy=route)
                for a in MODELS:
                    r[a+'_cm']=mean([by[i,w,a][key] for i in all_four])
                for a in POLICIES:
                    r['rl_pair_'+a+'_cm']=mean([by[i,w,a][key] for i in both])
                diff=[by[i,w,'high_only'][key]-by[i,w,'low_only'][key] for i in both]
                r['rl_pair_high_minus_low_cm']=mean(diff)
                r['high_wins']=sum(x < -baseline.EPS for x in diff)
                r['low_wins']=sum(x > baseline.EPS for x in diff)
                r['ties']=len(diff)-r['high_wins']-r['low_wins']
                r['scheduled_cm']=r[route+'_cm'];r['rl_pair_scheduled_cm']=r['rl_pair_'+route+'_cm']
                stages.append(r)
                same=dict(speed=speed,wave=w,phase=ph,n=len(stable),paths=' '.join(stable),scheduled_policy=route)
                for a in MODELS:same[a+'_cm']=mean([by[i,w,a][key] for i in stable])
                fixed_sets.append(same)
                for a in POLICIES:
                    for ref in ('fixed','mhe'):
                        pair=common((a,ref))
                        d=[by[i,w,a][key]-by[i,w,ref][key] for i in pair]
                        pairs.append(dict(speed=speed,wave=w,phase=ph,arm=a,reference=ref,n=len(pair),total=len(ids),
                           rl_cm=mean([by[i,w,a][key] for i in pair]),reference_cm=mean([by[i,w,ref][key] for i in pair]),
                           delta_cm=mean(d),wins=sum(x < -baseline.EPS for x in d),ties=sum(abs(x)<=baseline.EPS for x in d)))
                for i in ids:
                    per_path.append(dict(source_id=i,speed=speed,wave=w,phase=ph,scheduled_policy=route,
                                **{a+'_cm':by[i,w,a][key] for a in MODELS},scheduled_cm=by[i,w,route][key]))
    for name,rows in [('native_scores',records),('phases',stages),('versus_mpc',pairs),('completion',status),
                      ('same_paths_all_strengths',fixed_sets),('per_path',per_path)]:
        write_table(OUT/(name+'.csv'),rows)


def main(watch):
    p=read(OUT/'protocol.json');seal=digest(OUT/'protocol.json')
    assert read(OUT/'design_lock.json')['protocol_sha256']==seal
    assert all(digest(ROOT/k)==v for k,v in p['source_sha256'].items())
    nets={a:network(ROOT/params['file']) for a,params in p['weights'].items()}
    assert all(nets[a][1]==p['weights'][a]['sha256'] for a in POLICIES)
    history=old_scores()
    jobs=[(c,a) for c in p['cells'] for a in MODELS]
    records=[]
    while jobs:
        wait=[]
        for cell,arm in jobs:
            row=checked(cell,arm,nets.get(arm),history)
            if row is None:wait.append((cell,arm))
            else:records.append(row)
        if len(wait)<len(jobs):print('Verified',len(records),'of 384 native trajectories.',flush=True)
        jobs=wait
        if wait:
            if not watch:raise RuntimeError(f'{len(wait)} trajectories not ready')
            time.sleep(4)
    while watch and not (OUT/'done.json').exists():time.sleep(.5)
    assert read(OUT/'done.json')['new_runs']==sum(r['provenance']=='new' for r in records)==88
    assert read(OUT/'done.json')['protocol_sha256']==seal
    for c in p['cells']:
        group=[r for r in records if r['condition_id']==c['scene']['case_id'] and r['known_diagnostics']]
        assert len({r['state_sha256'] for r in group})==len({r['path_sha256'] for r in group})==1
    summarize(records)
    logs=[r for r in records if r['known_diagnostics']]
    save(OUT/'audit.json',dict(conditions=96,independent_runs=len(records),new_runs=88,
        reused_rl=104,reused_mpc=192,training_updates=0,native_logs=len(logs),paired_state_and_path=True,
        frozen_weights={a:x[1] for a,x in nets.items()},
        replayed_policy_actions=int(sum(r.get('policy_ticks',0) for r in logs)),
        max_policy_replay_diff_deg=max(r.get('actor_replay_deg',0) for r in logs),
        max_rebuilt_error_difference_m=max(r['header_reconstruction_m'] for r in logs)))


if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('--watch',action='store_true')
    main(cli.parse_args().watch)

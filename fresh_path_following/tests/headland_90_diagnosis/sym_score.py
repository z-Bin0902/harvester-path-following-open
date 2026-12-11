"""Audit closed-loop reflection projection, its actual steering commands, and its performance."""
import json
from pathlib import Path
import runpy

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/headland_90_diagnosis_20261127'
BASE=ROOT/'results/headland_90_20261127'
SC=runpy.run_path(str(ROOT/'tests/headland_90/score.py'))
ACTOR=runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
LIB=SC['LIB']


def main():
    protocol=json.loads((OUT/'sym_protocol.json').read_bytes())
    net=ACTOR['frozen_network']()
    reference=LIB['reference_windows']()
    rows=[]; pairs=[]; records={}
    for name in protocol['ids']:
        folder=OUT/'runs'/('SYM_'+name)
        item=SC['score'](folder,reference)
        original=SC['score'](BASE/'runs'/name,reference)
        cfg={k:v for k,v in item['decl'].items() if k not in ('id','intervention')}
        baseline_cfg={k:v for k,v in original['decl'].items() if k!='id'}
        assert cfg==baseline_cfg
        t,z=ACTOR['load'](folder)
        x=z[:,:12]
        ordinary=ACTOR['action'](net,x)
        reflected=ACTOR['action'](net,x*ACTOR['SIGN'])
        projected=3.2*(ordinary-reflected)/2
        request_diff=np.max(np.abs(projected-3.2*z[:,12]))
        cmd=np.clip(32*x[:,7]+projected,-32,32)
        command_diff=np.max(np.abs(cmd-np.rad2deg(z[:,13])))
        assert max(request_diff,command_diff)<2e-5
        row=item['row'].copy()
        row['diagnostic_policy']='SYM'
        for phase in ['initial','straight','bend','pure_arc','post_exit_6s']:
            k=phase+'_rms_cm'
            base=original['row'][k]
            row['base_'+k]=base
            row['change_'+k]=row[k]-base
        row['max_replay_increment_error_deg']=request_diff
        row['max_replay_applied_command_error_deg']=command_diff
        row['max_change_from_raw_request_on_visited_states_deg']=np.max(np.abs(projected-3.2*ordinary))
        rows.append(row)
        records[row['level'],row['direction']]=(item, original)
    for level in SC['LEFT_START']:
        left,lbase=records[level,'L']
        right,rbase=records[level,'R']
        pair=SC['paired'](left,right)
        pair['arm']='SYM'
        pair.update({'base_'+k:v for k,v in SC['paired'](lbase,rbase).items() if k not in ('level','arm')})
        pairs.append(pair)
    LIB['write'](OUT/'sym_scores.csv',rows)
    LIB['write'](OUT/'sym_pairs.csv',pairs)
    audit=dict(scored_trajectories=len(rows),pairs=len(pairs),scored_ticks=sum(sum(r[f'{ph}_ticks'] for ph in SC['PHASES']) for r in rows),
        max_observed_request_replay_error_deg=max(r['max_replay_increment_error_deg'] for r in rows),
        max_observed_applied_command_replay_error_deg=max(r['max_replay_applied_command_error_deg'] for r in rows),
        max_symmetry_defect_cm=max(r['max_mirror_residual_cm'] for r in pairs),
        max_station_symmetry_defect_cm=max(r['max_same_station_residual_cm'] for r in pairs),
        reached_path_end=sum(r['completed'] for r in rows), operational_pass=sum(r['accepted'] for r in rows),
        faults=sum(r['fault_count'] for r in rows),fallbacks=sum(r['fallback_count'] for r in rows),
        actuator_violations=sum(r['actuator_violations'] for r in rows),
        arc_degrees=90,force_n=0,mass_kg=7800,speed_mps=1)
    (OUT/'sym_audit.json').write_text(json.dumps(audit,indent=2)+'\n')
    print(json.dumps(audit,indent=2))

if __name__=='__main__':
    main()

"""Verify native logs and pair each disturbed run with its own no-force reference."""
import argparse
import csv
from collections import Counter
from pathlib import Path
import time

import numpy as np

from experiment import ARMS, OUT, baseline, digest, read, save, weight_for_speed
from omega_score import COUNTS, audit, network, numeric_log, series, write_table
from speed_score import add_middle

WAVES = ('B', 'W1', 'W2')
PHASES = ('initial', 'straight', 'switch1', 'switch2', 'switch3', 'switch4',
          'switch', 'middle1', 'middle2', 'middle', 'omega1', 'omega2', 'turns',
          'exit1', 'exit2', 'exit', 'turns_exit')
VX = '/r/logs/truth/'
SENSOR = '/r/logs/sensor/'


def expected_environment(scene, t):
    env = np.repeat(np.array([scene['speed_mps'], 0, 0, 0, 0, 1, .64, .64])[:, None], len(t), axis=1)
    if scene['force_n']:
        knots = np.arange(int(np.ceil(t[-1] / .1)) + 2) * .1
        ramp = (1 - np.cos(np.pi * np.minimum(knots / 4, 1))) / 2
        shape = (.68 * np.sin(2*np.pi/16 * knots + scene['slow_phase'])
                 + .32 * np.sin(2*np.pi/5 * knots + scene['fast_phase']))
        env[1] = np.interp(t, knots, scene['force_n'] * ramp * shape)
    return env


def speed_series(folder):
    tr = series(folder)
    t = tr['t_s']
    data = numeric_log(folder / 'run.mat', [VX+'t', VX+'values', SENSOR+'t', SENSOR+'values'])
    truth = np.interp(t, data[VX+'t'].ravel(), data[VX+'values'][3])
    measured = np.interp(t, data[SENSOR+'t'].ravel(), data[SENSOR+'values'][4])
    assert np.isfinite(truth).all() and np.isfinite(measured).all()
    return tr, truth, measured


def speed_stats(tr, actual, measured, target):
    use = tr['t_s'] >= 4 - 1e-8
    vals = actual[use]
    assert len(vals) and np.max(abs(measured - actual)) < 1e-8
    return dict(v_min=float(vals.min()), v_max=float(vals.max()), v05=float(np.percentile(vals, 5)),
                v95=float(np.percentile(vals, 95)), v_mean=float(vals.mean()),
                v_rms_dev=float(np.sqrt(np.mean((vals-target)**2))), v_ticks=int(len(vals)),
                v_sensor_truth_max_diff=float(np.max(np.abs(actual-measured))))


def operational(row):
    keys = ('turns', 'exit')
    if any(row[p+'_cm'] is None for p in keys):
        row.update(turns_exit_cm=None, turns_exit_ticks=None, turns_exit_peak_cm=None)
        return
    n = sum(row[p+'_ticks'] for p in keys)
    row.update(turns_exit_cm=float(np.sqrt(sum(row[p+'_cm']**2 * row[p+'_ticks'] for p in keys)/n)),
               turns_exit_ticks=int(n), turns_exit_peak_cm=max(row[p+'_peak_cm'] for p in keys))


def native_case(scene, arm, net, reference, archive_speed):
    case_id = scene['case_id']
    folder = OUT / 'test' / scene['level'] / case_id / arm
    cache = OUT/'case_audits'/case_id/(arm+'.json')
    # A worker writes result.json only after serializing the trace and all other native outputs.
    manifest = {k:digest(folder/k) for k in ('request.json','result.json','run.mat') if (folder/k).exists()}
    if cache.exists():
        existing = read(cache)
        if existing['manifest']==manifest and existing['protocol']==digest(OUT/'protocol.json'):
            return existing['row']
    env_at = lambda t: expected_environment(scene, t)
    row = audit(scene, arm, {'scheduled':net}, study=OUT, environment_at=env_at)
    add_middle(row)
    operational(row)
    row.update(source_id=scene['source_id'], wave=scene['wave'], force_n=scene['force_n'])
    if arm=='scheduled':
        row['network_sha256']=net[1]
    if row['known_diagnostics']:
        assert row['path_sha256']==reference['path_sha256'] and row['state_sha256']==reference['state_sha256']
        tr,vx,measured = speed_series(folder)
        row.update(speed_stats(tr, vx, measured, row['speed']))
        base_tr, base_vx = archive_speed
        use = (tr['t_s'] >= 4-1e-8) & (tr['t_s'] <= base_tr['t_s'][-1]+1e-8)
        delta = vx[use] - np.interp(tr['t_s'][use], base_tr['t_s'], base_vx)
        row['v_paired_rms_diff'] = float(np.sqrt(np.mean(delta**2)))
        if scene['wave']=='Z':
            row['zero_same_time_grid'] = np.array_equal(tr['t_s'],base_tr['t_s'])
            row['zero_same_status'] = all(row[k]==reference[k] for k in ('termination','completed','safe',*COUNTS))
            if row['zero_same_time_grid']:
                for key,label in [('ey_truth_m','ey_m'),('s_truth_m','s_m'),('delta_cmd_rad','cmd_rad')]:
                    row['zero_max_diff_'+label] = float(np.max(abs(tr[key]-base_tr[key])))
                row['zero_max_diff_vx'] = float(np.max(abs(vx-base_vx)))
            common=[p for p in PHASES if row[p+'_cm'] is not None and reference[p+'_cm'] is not None]
            row['zero_max_phase_diff_cm']=max(abs(row[p+'_cm']-reference[p+'_cm']) for p in common)
    save(cache,dict(manifest=manifest,protocol=digest(OUT/'protocol.json'),row=row))
    return row


def parse_csv(v):
    if v=='':return None
    if v in ('True','False'):return v=='True'
    try:return float(v)
    except ValueError:return v


def archived(protocol):
    csv_path=baseline.OUT/'phase_scores.csv'
    assert digest(csv_path)==protocol['baseline_phase_sha256']
    assert digest(baseline.OUT/'protocol.json')==protocol['base_protocol']
    with csv_path.open() as f:
        rows=[{k:parse_csv(v) for k,v in r.items()} for r in csv.DictReader(f) if r['arm'] in ARMS]
    streams={}
    for r in rows:
        source=r['case_id']
        r.update(source_id=source,wave='B',force_n=0,v_paired_rms_diff=0.)
        assert r['known_diagnostics'] and r['completed']
        folder=Path(r['source'])
        assert folder==baseline.OUT/'test/aligned'/source/r['arm']
        tr,vx,measured=speed_series(folder)
        r.update(speed_stats(tr,vx,measured,r['speed']))
        operational(r)
        streams[source,r['arm']]=(tr,vx)
    assert len(rows)==len(streams)==96
    return rows,streams


def avg(values):
    return float(np.mean(values)) if len(values) else None


def tables(rows):
    by={(r['source_id'],r['wave'],r['arm']):r for r in rows}
    paired_rows=[]; aggregate=[]; status=[]; exposure=[]
    for speed in baseline.SPEEDS:
        ids=sorted(r['source_id'] for r in rows if r['speed']==speed and r['arm']=='scheduled' and r['wave']=='B')
        assert len(ids)==8
        for wave in WAVES:
            for a in ARMS:
                own=[by[i,wave,a] for i in ids]
                known=[r for r in own if r['known_diagnostics']]
                status.append(dict(speed=speed,wave=wave,arm=a,total=len(own),completed=sum(r['completed'] for r in own),
                        clean=sum(r['safe'] for r in own),unknown=len(own)-len(known),
                        fallback_paths=sum(r['fallback_count']>0 for r in known),
                        fault_paths=sum(r['fault_count']>0 for r in known),**{k:int(sum(r[k] for r in known)) for k in COUNTS}))
                if known:
                    exposure.append(dict(speed=speed,wave=wave,arm=a,n=len(known),v_min=min(r['v_min'] for r in known),
                                     v_max=max(r['v_max'] for r in known),
                                     **{k:avg([r[k] for r in known]) for k in ('v_mean','v05','v95','v_rms_dev','v_paired_rms_diff')},
                                     max_sensor_truth_diff=max(r['v_sensor_truth_max_diff'] for r in known)))
            for p in PHASES:
                key=p+'_cm'
                common=[i for i in ids if all(by[i,wave,a][key] is not None for a in ARMS)]
                clean=[i for i in common if all(by[i,wave,a]['safe'] for a in ARMS)]
                rec=dict(speed=speed,wave=wave,phase=p,n=len(common),total=len(ids),clean_n=len(clean))
                for a in ARMS:
                    vals=[by[i,wave,a][key] for i in common]
                    rec[a+'_cm']=avg(vals)
                    rec[a+'_delta_cm']=avg([v-by[i,'B',a][key] for i,v in zip(common,vals)])
                    rec[a+'_clean_cm']=avg([by[i,wave,a][key] for i in clean])
                    rec[a+'_max_peak_cm']=max((by[i,wave,a][p+'_peak_cm'] for i in common),default=None)
                for other in ('fixed','mhe'):
                    rec['wins_'+other]=sum(by[i,wave,'scheduled'][key] < by[i,wave,other][key]-baseline.EPS for i in common)
                rec['wins_both']=sum(all(by[i,wave,'scheduled'][key]<by[i,wave,a][key]-baseline.EPS for a in ('fixed','mhe')) for i in common)
                aggregate.append(rec)
                for i in ids:
                    entry=dict(source_id=i,speed=speed,wave=wave,phase=p)
                    for a in ARMS:
                        v=by[i,wave,a][key]
                        entry[a+'_cm']=v
                        entry[a+'_delta_cm']=v-by[i,'B',a][key] if v is not None else None
                        entry[a+'_completed']=by[i,wave,a]['completed']
                        entry[a+'_safe']=by[i,wave,a]['safe']
                    paired_rows.append(entry)
    for name,records in [('phase_scores',rows),('paired_paths',paired_rows),('three_controllers',aggregate),
                         ('speed_exposure',exposure),('completion',status)]:
        write_table(OUT/(name+'.csv'),records)


def main(watch):
    p=read(OUT/'protocol.json');old=read(baseline.OUT/'protocol.json')
    baseline.audit_weights(old)
    assert all(digest(baseline.ROOT/f)==sha for f,sha in p['native_sources'].items())
    nets={v:network(weight_for_speed(old,v)) for v in baseline.SPEEDS}
    base_rows,streams=archived(p)
    ref={(r['source_id'],r['arm']):r for r in base_rows}
    todo=[(c,a) for c in p['test'] for a in ARMS]
    new=[]
    while todo:
        ready=[(c,a) for c,a in todo if (OUT/'test'/c['level']/c['case_id']/a/'result.json').is_file()]
        if not ready:
            if not watch:raise RuntimeError(f'{len(todo)} native results still pending')
            time.sleep(5)
            continue
        for c,a in ready:
            pair=(c['source_id'],a)
            row=native_case(c,a,nets[c['speed_mps']],ref[pair],streams[pair])
            new.append(row);todo.remove((c,a))
        print('Verified',len(new),'of 198 new native trials.',flush=True)
    if watch:
        while not (OUT/'done.json').exists():time.sleep(.5)
    done=read(OUT/'done.json');assert len(new)==done['runs']==198
    assert digest(OUT/'protocol.json')==done['protocol_sha256']==read(OUT/'design_lock.json')['protocol_sha256']
    zero=[r for r in new if r['wave']=='Z'];dist=[r for r in new if r['wave']!='Z']
    assert len(zero)==6 and len(dist)==192
    write_table(OUT/'zero_replays.csv',zero)
    tables(base_rows+dist)
    known=[r for r in dist if r['known_diagnostics']]
    save(OUT/'audit.json',dict(archived_runs=len(base_rows),zero_replays=len(zero),perturbed_runs=len(dist),
        new_disturbed_native_trajectories=len(known),training_updates=0,terminations=dict(Counter(r['termination'] for r in dist)),
        completed=sum(r['completed'] for r in dist),clean=sum(r['safe'] for r in dist),
        checked_policy_commands=sum(r.get('policy_ticks',0) for r in known),
        max_policy_replay_deg=max(r.get('actor_replay_deg',0) for r in known),
        max_header_error_rebuild_m=max(r['header_reconstruction_m'] for r in known),
        max_measured_actual_speed_diff=max(r['v_sensor_truth_max_diff'] for r in known),
        matched_paths_and_initial_states=True,trajectory_phase_errors_equal_weights_by_path=True))
    print('Saved all paired scores.',flush=True)


if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--watch',action='store_true')
    main(cli.parse_args().watch)

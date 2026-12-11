"""Freeze at the first completed exit window and measure the value of subsequent updates."""
import csv
import itertools
import json
import sys
from pathlib import Path
from statistics import mean

import h5py
import numpy as np
import repeat

pool = repeat.pool
root = repeat.forecast.PRIMARY
short_probe = 'boot' in sys.argv[2:]
worker_study = root / 'early_probe' if short_probe else repeat.OUT
out = worker_study / 'second_turn'


def pairs():
    sources = [
        ('first', repeat.forecast.OUT / 'protocol.json', repeat.forecast.OUT / 'runs/cold/forecast/online'),
        ('second', repeat.OUT / 'protocol.json', repeat.OUT / 'runs/repeat/cold_online'),
    ]
    if short_probe:
        sources = [
            ('first', worker_study / 'protocol.json', worker_study / 'runs/cold/boot/online'),
            ('second', repeat.OUT / 'protocol.json', worker_study / 'runs/replica_cold/boot/online'),
        ]
    for block, protocol, histories in sources:
        experiment = pool.read(protocol)
        for scene, seed in itertools.product(experiment['holdout'], experiment['seeds']):
            original = histories / scene['id'] / str(seed)
            output = out / 'runs' / block / scene['id'] / str(seed)
            yield block, original, output


def run():
    pool.immutable(out / 'design.json', dict(
        population='All eight roads and all three fresh policy seeds per road in the two independent blocks.',
        policy=('Short-excitation velocity forecast with updates every five transitions.' if short_probe
                else 'Original fixed velocity forecast with updates every ten transitions.'),
        event='First complete turn exit plus six seconds. The same event time from the paired online prefix is used as the cutoff for the frozen twin. No score from the second turn is used to select the fork.',
        comparison='Both arms learn from zero through the event. Freeze further fitting in one arm only. Keep plant state, sensor and controller histories, and current planning enabled in both. Score turn two, including every planned exit.',
    ))
    pool.OUT = root
    jobs = []
    for _, original, output in pairs():
        t = pool.measure(original)['turns'][0]['turn_out_s']
        assert t is not None
        job = pool.read(original / 'request.json')
        jobs.append(dict(job, directory=str(output), phase='paired_exit',
                         budget=t + 6, study_hash=repeat.base.hashfile(out / 'design.json')))
    pool.batch(jobs, repeat.fleet.workers(worker_study))


def score():
    pool.OUT = root
    rows = []
    for block, original, output in pairs():
        cut = pool.read(output / 'request.json')['budget']
        with h5py.File(original / 'run.mat') as left, h5py.File(output / 'run.mat') as right:
            a = left['ticks'][:].T
            b = right['ticks'][:].T
            current = a[:, 0] <= cut + 1.e-8
            assert np.array_equal(a[current], b[b[:, 0] <= cut + 1.e-8], equal_nan=True)
            versions = b[b[:, 0] >= cut, 10]
            assert np.all(versions == b[current.sum()-1, 10])
            assert a[-1, 10] > versions[-1]
            t1 = left['r/logs/truth/t'][:].ravel()
            t2 = right['r/logs/truth/t'][:].ravel()
            before = t1 <= cut + 1.e-8
            assert np.array_equal(t1[before], t2[t2 <= cut + 1.e-8])
            assert np.array_equal(left['r/logs/truth/values'][:].T[before],
                                  right['r/logs/truth/values'][:].T[t2 <= cut + 1.e-8], equal_nan=True)
        one = pool.measure(output)
        two = pool.measure(original)
        row = dict(block=block, case=one['case'], seed=original.name, fork_s=cut,
                   identical_control_ticks=int(current.sum()), identical_truth_times=int(before.sum()),
                   additional_updates=int(a[-1, 10] - versions[-1]),
                   frozen_source=str(output.relative_to(root)), online_source=str(original.relative_to(root)))
        for label, trip in [('frozen', one), ('online', two)]:
            section = trip['turns'][1]
            row[label + '_complete'] = trip['complete']
            for name in ['rms', 'arc', 'peak', 'retained', 'seconds']:
                row[label + '_' + name] = section[name]
        rows.append(row)
    def write_table(name, entries):
        with (out / name).open('w', encoding='utf-8-sig', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=entries[0])
            writer.writeheader()
            writer.writerows(entries)
    write_table('逐对第二弯.csv', rows)
    summary = []
    for block in ['first', 'second', 'both']:
        selected = [r for r in rows if block == 'both' or r['block'] == block]
        paired = [r for r in selected if r['online_rms'] is not None and r['frozen_rms'] is not None]
        for arm in ['frozen', 'online']:
            summary.append(dict(block=block, arm=arm, planned=len(selected), paired=len(paired),
                                complete=sum(r[arm + '_complete'] for r in selected),
                                rms_cm=mean(r[arm + '_rms'] for r in paired),
                                arc_cm=mean(r[arm + '_arc'] for r in paired),
                                retained=sum(r[arm + '_retained'] for r in selected)))
    write_table('继续学习的第二弯成绩.csv', summary)
    (out / 'verification.json').write_text(json.dumps(dict(pairs=len(rows),
          identical_state_and_actions_through_gate=True,
          max_paired_command_error_rad=max(pool.read(root / r[k] / 'result.json')['command_error']
                for r in rows for k in ['frozen_source','online_source'])), indent=2))


if __name__ == '__main__':
    if sys.argv[1] == 'run':
        run()
    elif sys.argv[1] == 'score':
        score()

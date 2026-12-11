"""Approved R3 package (docs/RL_BC_SEED_R3_PROTOCOL.md): BC-D seed reproduction. Determinism re-train of BC-D with
the R2 seed, BC-D and BC-E with three new seeds (epoch cap 400), closed-loop evaluation (D: C1 + unified holdout,
E: C1 only).

Modes: protect, run (JVM, BC, 132 evaluation runs, table, figures; stop rules of the protocol), table, close.
MATLAB ledger 5400 s, 600 s per process, no retries.
"""
from pathlib import Path
import csv, hashlib, importlib.util, json, math, os, signal, statistics, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
R2 = ROOT / 'results/rl_bc_improve_r2_20261105'
C1 = ROOT / 'results/mpc_confirm_c1_20261028/matrix'
OUT = ROOT / 'results/rl_bc_seed_r3_20261108'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 5400, 600
PROTECT = ['src', 'init_pfcs18_params.m', 'results/rl_mpg_teacher_r1_20261104', 'results/rl_bc_improve_r2_20261105',
           'results/mpc_confirm_c1_20261028', 'tests/unified_four_algorithm_20261023', 'tests/mpc_confirm_c1',
           'tests/frozen_fusion_evidence', 'tests/rl_bc_improve_r2', 'docs/MHE_MPC_FREEZE.md',
           'docs/RL_BC_IMPROVE_R2_PROTOCOL.md', 'docs/RL_BC_SEED_R3_PROTOCOL.md']
HOLD = [4, 9, 14]
SEEDS = {1: 2026090601, 2: 2026090602, 3: 2026090603, 4: 2026090604}
NEW = (2, 3, 4)
DATA = {'D': R2 / 'data/teacher_data_D.mat', 'E': R1 / 'data/teacher_data.mat'}
JVM_OK = 'JVM 17.0.20.1+1 SHA ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad'
q = lambda p: str(p).replace("'", "''")


def digest(p):
    h = hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def write(p, v):
    Path(p).write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n')


def read(p):
    return json.loads(Path(p).read_text())


def used():
    p = OUT / 'matlab_ledger.json'
    return sum(e['seconds'] for e in read(p)) if p.exists() else 0.0


def walk(path):
    # stat-based recursion: rglob/os.walk can misreport directories on this volume
    if os.path.isfile(path):
        yield path
        return
    for name in sorted(os.listdir(path)):
        p = os.path.join(path, name)
        if name in ('.DS_Store', 'slprj'):
            continue
        if os.path.isdir(p):
            yield from walk(p)
        elif os.path.isfile(p):
            yield p


def files(tops):
    return {os.path.relpath(p, ROOT): digest(p) for top in tops for p in walk(str(ROOT / top))}


def protect():
    OUT.mkdir()
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': 'Approve R3',
                                       'protocol': 'docs/RL_BC_SEED_R3_PROTOCOL.md', 'seeds': SEEDS,
                                       'bc_trainings': 7, 'evaluation_runs': 132,
                                       'bc_epochs_cap_override': {'from': 100, 'to': 400},
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'src_changed': [], 'default_policy_replaced': False, 'conclusion_allowed': False})
    snap = files(PROTECT)
    write(OUT / 'protected_before.json', snap)
    print(f'PROTECT files={len(snap)}', flush=True)


def stage(name, expr, limit):
    limit = min(limit, CAP - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    d = OUT / name
    d.mkdir(parents=True)
    env = dict(os.environ, MATLAB_JAVA=JAVA)
    began = time.time(); timed_out = False
    with (d / 'console.log').open('wb') as log:
        proc = subprocess.Popen([MATLAB, '-batch', expr], stdout=log, stderr=subprocess.STDOUT, env=env, cwd=str(d),
                                start_new_session=True)
        while proc.poll() is None:
            if time.time() - began >= limit - 3:
                timed_out = True
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL); proc.wait()
                break
            time.sleep(0.2)
    elapsed = time.time() - began
    rec = {'exit_code': proc.returncode, 'timed_out': timed_out, 'elapsed_seconds': elapsed,
           'status': 'TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE')}
    write(d / 'attempt.json', rec)
    p = OUT / 'matlab_ledger.json'
    e = read(p) if p.exists() else []
    e.append({'name': name, 'seconds': elapsed, 'finished_unix': time.time()}); write(p, e)
    print(f"END {name}: {rec['status']} {elapsed:.0f}s ledger {used():.0f}s", flush=True)
    return d, rec


def budget_ok():
    return CAP - used() >= CASE_LIMIT


def run():
    src = files(['src'])
    steps, stop, ok = [], '', {}
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
        stop = 'JVM_CHECK_FAILED'

    def bc(arm, k):
        name = f'bc_{arm}_s{k:02d}'
        if stop or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or 'BUDGET'}); ok[(arm, k)] = False; return
        ref = q(R2 / 'bc_D/bc_policy.mat') if (arm, k) == ('D', 1) else ''
        d, rec = stage(name, f"addpath('{q(TEST)}');r3_bc('{q(ROOT)}','{q(OUT / name)}','{q(DATA[arm])}',"
                             f"{SEEDS[k]},'{ref}');", 600)
        ok[(arm, k)] = rec['status'] == 'RETURNED' and (d / 'bc_policy.mat').exists()
        extra = read(d / 'determinism.json') if (d / 'determinism.json').exists() else None
        steps.append({'step': name, 'passed': ok[(arm, k)], 'determinism': extra, **rec})

    def roll(arm, k, sset, n, v):
        name = f'roll_{arm}_s{k:02d}/' + (f'c1_s{n:02d}' if sset == 'c1' else f'hold_s{n:02d}_v{v}')
        if stop or not ok.get((arm, k)) or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED',
                          'reason': stop or ('BUDGET' if ok.get((arm, k)) else 'NO_POLICY')}); return
        policy = OUT / f'bc_{arm}_s{k:02d}' / 'bc_policy.mat'
        d, rec = stage(name, f"addpath('{q(TEST)}');r3_case('{q(ROOT)}','{q(policy)}','{q(OUT / name)}',"
                             f"\"{sset}\",{n},{max(v, 1)});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'passed': rec['status'] == 'RETURNED' and s.get('passed') is True,
                      'termination': s.get('termination'), 'outcome': s.get('outcome'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), **rec})

    for k in (1,) + NEW:
        bc('D', k)
    for k in NEW:
        for n in range(1, 17):
            roll('D', k, 'c1', n, 0)
    for k in NEW:
        for n in HOLD:
            for v in range(1, 5):
                roll('D', k, 'unified', n, v)
    for k in NEW:
        bc('E', k)
    for k in NEW:
        for n in range(1, 17):
            roll('E', k, 'c1', n, 0)
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    if not stop:
        table()
        if CAP - used() > 90:
            stage('figures', f"addpath('{q(TEST)}');r3_figures('{q(ROOT)}','{q(OUT)}');", 300)
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def rolldir(arm, k):
    if arm == 'R1':
        return R1 / 'roll'
    if k == 1:
        return R2 / f'roll_{arm}'
    return OUT / f'roll_{arm}_s{k:02d}'


def bcjson(arm, k):
    if arm == 'R1':
        return R1 / 'bc/bc.json'
    return (R2 / f'bc_{arm}/bc.json') if k == 1 else (OUT / f'bc_{arm}_s{k:02d}/bc.json')


def tail_rms(path, seconds=30.0):
    r = list(csv.DictReader(open(path)))
    t = [float(x['t_s']) for x in r]
    ey = [float(x['ey_truth_m']) for x in r]
    sel = [e for ti, e in zip(t, ey) if ti >= t[-1] - seconds]
    return math.sqrt(sum(e * e for e in sel) / len(sel)) if sel else None


def table():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    SP = (.8, 1.0, 1.25, 2.0)
    ref = {}
    for n in range(1, 17):
        ref[n] = {a: cm.case(a, 'K0', n) for a in ('F', 'FG', 'MPG')}
    keys = [('R1', 0)] + [('D', k) for k in SEEDS] + [('E', k) for k in SEEDS]
    rows, seeds = [], {}
    for arm, k in keys:
        tag = 'R1' if arm == 'R1' else f'{arm}_s{k:02d}'
        base = rolldir(arm, k)
        recs = []
        for n in range(1, 17):
            d = base / f'c1_s{n:02d}'
            s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
            row = {'arm': arm, 'seed_index': k, 'tag': tag, 'scene': n, 'speed': cm.SPEED[n], 'path': cm.PATH[n],
                   'outcome': s.get('outcome'),
                   'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
                   'peak_cm': 100 * s['peak_m'] if s.get('peak_m') is not None else None,
                   'violations': sum((s.get(v) or 0) for v in cm.VIOLATIONS) if s else None,
                   'MPG_full_cm': 100 * ref[n]['MPG']['full_rmse_m']}
            if (d / 'series.csv').exists():
                for kk, v in cm.windows(d / 'series.csv').items():
                    if kk.endswith('_rms_m'):
                        row[f'{kk[:-6]}_rms_cm'] = 100 * v
                if n == 16:
                    row['tail30_rms_cm'] = 100 * tail_rms(d / 'series.csv')
            recs.append(row)
        rows += recs
        okr = [r for r in recs if r['full_cm'] is not None]
        succ = sum(r['outcome'] == 'SUCCESS' for r in recs)
        gap = 100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr) / len(okr) if okr else None
        mean = lambda key, rr: (sum(r[key] for r in rr if r.get(key) is not None) /
                                max(1, sum(1 for r in rr if r.get(key) is not None))) if rr else None
        bcj = read(bcjson(arm, k)) if bcjson(arm, k).exists() else None
        e = {'arm': arm, 'seed_index': k, 'seed': SEEDS.get(k) if arm != 'R1' else (bcj or {}).get('seed'),
             'scenes_run': len(okr), 'success': succ, 'gap_vs_mpg_pct': gap,
             'meets': succ == 16 and len(okr) == 16 and gap is not None and gap <= 35,
             'mean_full_cm': mean('full_cm', okr),
             'by_speed_gap_vs_mpg_pct': {str(sp): (100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr if r['speed'] == sp)
                                                   / max(1, sum(1 for r in okr if r['speed'] == sp))) for sp in SP},
             'window_means_cm': {w: mean(f'{w}_rms_cm', okr) for w in cm.WINDOWS},
             'straight_by_speed_cm': {str(sp): mean('straight_rms_cm', [r for r in okr if r['speed'] == sp]) for sp in SP},
             'scene16_tail30_rms_cm': next((r.get('tail30_rms_cm') for r in recs if r['scene'] == 16), None),
             'max_peak_cm': max((r['peak_cm'] for r in okr), default=None),
             'violations': sum((r['violations'] or 0) for r in okr),
             'bc': {x: bcj.get(x) for x in ('selected_epoch', 'epochs_run', 'validation_increment_rmse',
                                            'train_increment_rmse', 'train_samples', 'seed')} if bcj else None}
        if arm != 'E':
            hold = []
            for n in HOLD:
                for v in range(1, 5):
                    p = base / f'hold_s{n:02d}_v{v}' / 'summary.json'
                    s = read(p) if p.exists() else {}
                    hold.append({'scene': n, 'variant': v, 'outcome': s.get('outcome'),
                                 'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None})
            e['holdout'] = hold
        seeds[tag] = e
    r1h = {(h['scene'], h['variant']): h['full_cm'] for h in seeds['R1']['holdout']}
    for tag, e in seeds.items():
        if e['arm'] == 'D':
            pr = [(h['full_cm'], r1h[(h['scene'], h['variant'])]) for h in e['holdout']
                  if h['full_cm'] is not None and r1h.get((h['scene'], h['variant'])) is not None]
            e['holdout_success'] = sum(h['outcome'] == 'SUCCESS' for h in e['holdout'])
            e['holdout_vs_r1_pct'] = 100 * sum(a / b - 1 for a, b in pr) / len(pr) if pr else None
            e['holdout_mean_cm'] = sum(a for a, _ in pr) / len(pr) if pr else None
    mpg = {'window_means_cm': {w: sum(100 * ref[n]['MPG'][f'{w}_rms_m'] for n in ref) / 16 for w in cm.WINDOWS},
           'straight_by_speed_cm': {str(sp): sum(100 * ref[n]['MPG']['straight_rms_m'] for n in ref if cm.SPEED[n] == sp) / 4
                                    for sp in SP}}
    s16 = C1 / 'mp5h_k0_s16' / 'series.csv'
    mpg['scene16_tail30_rms_cm'] = 100 * tail_rms(s16) if s16.exists() else None
    mpg['holdout_note'] = 'no MPG holdout runs in R1/R2/R3'
    dg = [seeds[f'D_s{k:02d}']['gap_vs_mpg_pct'] if seeds[f'D_s{k:02d}']['scenes_run'] == 16 and
          seeds[f'D_s{k:02d}']['gap_vs_mpg_pct'] is not None else math.inf for k in SEEDS]
    med = statistics.median(dg)
    new_meet = [seeds[f'D_s{k:02d}']['meets'] for k in NEW]
    verdict = 'REPRODUCED' if all(new_meet) else ('UNSTABLE' if med <= 35 else 'NOT_REPRODUCED')
    pairs = {f's{k:02d}': (seeds[f'D_s{k:02d}']['gap_vs_mpg_pct'] - seeds[f'E_s{k:02d}']['gap_vs_mpg_pct'])
             if seeds[f'D_s{k:02d}']['scenes_run'] == 16 and seeds[f'E_s{k:02d}']['scenes_run'] == 16 else None
             for k in SEEDS}
    pv = [v for v in pairs.values() if v is not None]
    det = OUT / 'bc_D_s01/determinism.json'
    fin = lambda x: None if math.isinf(x) else x  # missing seed counted as +inf in the median, stored as null
    reading = {'verdict': verdict, 'new_seeds_meeting': sum(new_meet), 'd_gaps_pct': [fin(x) for x in dg],
               'd_median_gap_pct': fin(med),
               'paired_data_effect_pct_points': pairs,
               'paired_data_effect_mean': sum(pv) / len(pv) if pv else None,
               'paired_data_effect_all_negative': bool(pv) and len(pv) == 4 and all(v < 0 for v in pv),
               'determinism': read(det) if det.exists() else None}
    write(OUT / 'comparison.json', {'seeds': seeds, 'mpg_reference': mpg, 'reading': reading, 'conclusion_allowed': False})
    flat = []
    for tag, e in seeds.items():
        f = {'tag': tag, 'arm': e['arm'], 'seed_index': e['seed_index'], 'gap_vs_mpg_pct': e['gap_vs_mpg_pct'],
             'success': e['success'], 'scenes_run': e['scenes_run'], 'max_peak_cm': e['max_peak_cm'],
             'scene16_tail30_rms_cm': e['scene16_tail30_rms_cm'], 'holdout_mean_cm': e.get('holdout_mean_cm')}
        for sp, v in e['by_speed_gap_vs_mpg_pct'].items():
            f[f'gap_{sp}'] = v
        for sp, v in e['straight_by_speed_cm'].items():
            f[f'straight_{sp}'] = v
        for w, v in e['window_means_cm'].items():
            f[f'win_{w}'] = v
        flat.append(f)
    flat.append({'tag': 'MPG', 'arm': 'MPG', 'seed_index': 0, 'gap_vs_mpg_pct': 0,
                 'scene16_tail30_rms_cm': mpg['scene16_tail30_rms_cm'],
                 **{f'straight_{sp}': v for sp, v in mpg['straight_by_speed_cm'].items()},
                 **{f'win_{w}': v for w, v in mpg['window_means_cm'].items()}})
    for name, recs in (('figure_seeds.csv', flat), ('figure_rows.csv', rows)):
        ks = sorted({k for r in recs for k in r})
        with (OUT / name).open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=ks); w.writeheader()
            for r in recs:
                w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in ks})
    print(json.dumps({'reading': reading, 'gaps': {t: e['gap_vs_mpg_pct'] for t, e in seeds.items()}}, indent=1,
                     default=str), flush=True)


def close():
    before = read(OUT / 'protected_before.json')
    now = files(PROTECT)
    changed = sorted(k for k, v in before.items() if now.get(k) != v)
    added = sorted(set(now) - set(before))
    write(OUT / 'protected_check.json', {'files': len(before), 'files_now': len(now), 'changed_or_missing': changed,
                                         'added': added, 'passed': changed == [] and added == [],
                                         'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)}/{len(now)} changed={changed} added={added} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'table': table, 'close': close}[sys.argv[1]]()

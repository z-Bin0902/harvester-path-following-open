"""Approved R5 package (docs/RL_BC_TURNIN_R5_PROTOCOL.md): 15 late-turn-in frozen-MPG teacher runs at 2.0 m/s, data L
(R4 M + new runs + their mirror), BC with seeds s01-s04, closed-loop evaluation (C1 16 + unified holdout 12 per seed),
and the validation set V (3 runs) for the four R4 M policies and the four L policies.

Modes: protect, run (stop rules of the protocol), table, close. MATLAB ledger 7200 s, 600 s per process, no retries.
"""
from pathlib import Path
import csv, hashlib, importlib.util, json, math, os, signal, statistics, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
R4 = ROOT / 'results/rl_bc_coverage_r4_20261112'
C1 = ROOT / 'results/mpc_confirm_c1_20261028/matrix'
OUT = ROOT / 'results/rl_bc_turnin_r5_20261113'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 7200, 600
PROTECT = ['src', 'init_pfcs18_params.m', 'results/rl_mpg_teacher_r1_20261104', 'results/rl_bc_improve_r2_20261105',
           'results/rl_bc_seed_r3_20261108', 'results/rl_bc_coverage_r4_20261112', 'results/mpc_confirm_c1_20261028',
           'results/mhe_actuator_stage2_20261024/peff_attempt_01', 'results/frozen_fusion_mhe_evidence_20261021/prepared.mat',
           'tests/unified_four_algorithm_20261023', 'tests/mpc_confirm_c1', 'tests/frozen_fusion_evidence',
           'tests/rl_bc_improve_r2', 'tests/rl_bc_seed_r3', 'tests/rl_bc_coverage_r4', 'docs/MHE_MPC_FREEZE.md',
           'docs/RL_BC_IMPROVE_R2_PROTOCOL.md', 'docs/RL_BC_SEED_R3_PROTOCOL.md', 'docs/RL_BC_COVERAGE_R4_PROTOCOL.md',
           'docs/RL_BC_TURNIN_R5_PROTOCOL.md']
HOLD = [4, 9, 14]
SEEDS = {1: 2026090601, 2: 2026090602, 3: 2026090603, 4: 2026090604}
TURNIN_SCENES = (4, 8, 12)
TURNIN_TOL_S = 0.4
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
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': 'Do R5 first',
                                       'protocol': 'docs/RL_BC_TURNIN_R5_PROTOCOL.md', 'seeds': SEEDS,
                                       'teacher_runs': 15, 'bc_trainings': 4, 'evaluation_runs': 112,
                                       'validation_runs': 24, 'bc_epochs_cap_override': {'from': 100, 'to': 400},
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
    if not stop:
        # no-simulation preflight: scene construction and the data script on the R4 M data
        d, rec = stage('preflight', f"addpath('{q(TEST)}');r5_preflight('{q(ROOT)}','{q(OUT / 'preflight')}');", 600)
        if not (rec['status'] == 'RETURNED' and 'PREFLIGHT_OK' in (d / 'console.log').read_text(errors='replace')):
            stop = 'PREFLIGHT_FAILED'
        steps.append({'step': 'preflight', 'passed': not stop, **rec})
    for k in range(1, 16):
        name = f'teacher/t{500 + k}'
        if stop or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or 'BUDGET'}); continue
        d, rec = stage(name, f"addpath('{q(TEST)}');r5_teacher('{q(ROOT)}','{q(OUT / name)}','teacher',{k});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'label': s.get('label'), 'outcome': s.get('outcome'),
                      'steering_excursions': s.get('steering_excursions'), 'full_rmse_m': s.get('full_rmse_m'),
                      'peak_m': s.get('peak_m'), **rec})
    data_ok = False
    if not stop and budget_ok():
        d, rec = stage('data', f"addpath('{q(TEST)}');r5_data('{q(ROOT)}','{q(R4 / 'data/teacher_data_M.mat')}',"
                               f"'{q(OUT / 'teacher')}','{q(OUT / 'data')}');", 600)
        data_ok = rec['status'] == 'RETURNED' and (d / 'teacher_data_L.mat').exists()
        steps.append({'step': 'data', 'passed': data_ok, **rec})
    for k in SEEDS:
        name = f'bc_L_s{k:02d}'
        if stop or not data_ok or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or ('NO_DATA' if not data_ok else 'BUDGET')})
            ok[('L', k)] = False; continue
        d, rec = stage(name, f"addpath('{q(ROOT / 'tests/rl_bc_seed_r3')}');r3_bc('{q(ROOT)}','{q(OUT / name)}',"
                             f"'{q(OUT / 'data/teacher_data_L.mat')}',{SEEDS[k]},'');", 600)
        ok[('L', k)] = rec['status'] == 'RETURNED' and (d / 'bc_policy.mat').exists()
        steps.append({'step': name, 'passed': ok[('L', k)], **rec})
    for k in SEEDS:
        ok[('M', k)] = (R4 / f'bc_M_s{k:02d}' / 'bc_policy.mat').exists()

    def policy(arm, k):
        return (R4 / f'bc_M_s{k:02d}' / 'bc_policy.mat') if arm == 'M' else (OUT / f'bc_L_s{k:02d}' / 'bc_policy.mat')

    def roll(arm, k, sset, n, v, name):
        if stop or not ok.get((arm, k)) or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED',
                          'reason': stop or ('BUDGET' if ok.get((arm, k)) else 'NO_POLICY')}); return
        d, rec = stage(name, f"addpath('{q(TEST)}');r5_case('{q(ROOT)}','{q(policy(arm, k))}','{q(OUT / name)}',"
                             f"\"{sset}\",{n},{max(v, 1)});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'passed': rec['status'] == 'RETURNED' and s.get('passed') is True,
                      'termination': s.get('termination'), 'outcome': s.get('outcome'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), **rec})

    for k in SEEDS:
        for n in range(1, 17):
            roll('L', k, 'c1', n, 0, f'roll_L_s{k:02d}/c1_s{n:02d}')
    for k in SEEDS:
        for n in HOLD:
            for v in range(1, 5):
                roll('L', k, 'unified', n, v, f'roll_L_s{k:02d}/hold_s{n:02d}_v{v}')
    for arm in ('M', 'L'):
        for k in SEEDS:
            for n in (1, 2, 3):
                roll(arm, k, 'v', n, 0, f'val_{arm}_s{k:02d}/v{n}')
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    if not stop:
        table()
        if CAP - used() > 90:
            stage('figures', f"addpath('{q(TEST)}');r5_figures('{q(ROOT)}','{q(OUT)}');", 300)
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def rolldir(arm, k):
    if arm == 'R1':
        return R1 / 'roll'
    return R4 / f'roll_M_s{k:02d}' if arm == 'M' else OUT / f'roll_L_s{k:02d}'


def bcjson(arm, k):
    if arm == 'R1':
        return R1 / 'bc/bc.json'
    return R4 / f'bc_M_s{k:02d}/bc.json' if arm == 'M' else OUT / f'bc_L_s{k:02d}/bc.json'


def load_series(p):
    r = list(csv.DictReader(open(p)))
    return {'t': [float(x['t_s']) for x in r], 'ey': [float(x['ey_truth_m']) for x in r],
            'k': [float(x['kappa_per_m']) for x in r], 'd': [float(x['delta_cmd_rad']) * 180 / math.pi for x in r]}


def turn_in(p, th=20.0):
    """time of the first |steering command| > th deg relative to the first bend start (s)"""
    S = load_series(p)
    i0 = next(i for i, k in enumerate(S['k']) if abs(k) > 1e-9)
    j = next((i for i, d in enumerate(S['d']) if abs(d) > th and S['t'][i] >= S['t'][i0] - 3.0), None)
    return None if j is None else S['t'][j] - S['t'][i0]


def tail_rms(path, seconds=30.0):
    S = load_series(path)
    sel = [e for ti, e in zip(S['t'], S['ey']) if ti >= S['t'][-1] - seconds]
    return math.sqrt(sum(e * e for e in sel) / len(sel)) if sel else None


def spearman(x, y):
    def rank(v):
        s = sorted(range(len(v)), key=lambda i: v[i]); r = [0] * len(v)
        for k, i in enumerate(s):
            r[i] = k + 1
        return r
    rx, ry, n = rank(x), rank(y), len(x)
    return 1 - 6 * sum((a - b) ** 2 for a, b in zip(rx, ry)) / (n * (n * n - 1)) if n > 2 else None


def table():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    SP = (.8, 1.0, 1.25, 2.0)
    ref = {n: {a: cm.case(a, 'K0', n) for a in ('F', 'FG', 'MPG')} for n in range(1, 17)}
    mpg_turn = {n: turn_in(C1 / f'mp5h_k0_s{n:02d}' / 'series.csv') for n in TURNIN_SCENES}
    keys = [('R1', 0)] + [(a, k) for a in ('M', 'L') for k in SEEDS]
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
                   'MPG_full_cm': 100 * ref[n]['MPG']['full_rmse_m'], 'F_full_cm': 100 * ref[n]['F']['full_rmse_m']}
            if (d / 'series.csv').exists():
                for kk, v in cm.windows(d / 'series.csv').items():
                    if kk.endswith('_rms_m'):
                        row[f'{kk[:-6]}_rms_cm'] = 100 * v
                if n == 16:
                    row['tail30_rms_cm'] = 100 * tail_rms(d / 'series.csv')
                if n in TURNIN_SCENES and s.get('outcome') == 'SUCCESS':
                    ti = turn_in(d / 'series.csv')
                    row['turnin20_s'] = ti
                    row['turnin20_lag_s'] = None if ti is None else ti - mpg_turn[n]
            recs.append(row)
        rows += recs
        okr = [r for r in recs if r['full_cm'] is not None]
        succ = sum(r['outcome'] == 'SUCCESS' for r in recs)
        gap = 100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr) / len(okr) if okr else None
        gapF = 100 * sum(r['full_cm'] / r['F_full_cm'] - 1 for r in okr) / len(okr) if okr else None
        mean = lambda key, rr: (sum(r[key] for r in rr if r.get(key) is not None and not math.isnan(r[key])) /
                                max(1, sum(1 for r in rr if r.get(key) is not None and not math.isnan(r[key])))) if rr else None
        bcj = read(bcjson(arm, k)) if bcjson(arm, k).exists() else None
        hold = []
        for n in HOLD:
            for v in range(1, 5):
                p = base / f'hold_s{n:02d}_v{v}' / 'summary.json'
                s = read(p) if p.exists() else {}
                hold.append({'scene': n, 'variant': v, 'outcome': s.get('outcome'),
                             'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None})
        lags = [r.get('turnin20_lag_s') for r in recs if r['scene'] in TURNIN_SCENES]
        e = {'arm': arm, 'seed_index': k, 'seed': SEEDS.get(k) if arm != 'R1' else (bcj or {}).get('seed'),
             'scenes_run': len(okr), 'success': succ, 'gap_vs_mpg_pct': gap, 'gap_vs_f_pct': gapF,
             'meets': succ == 16 and len(okr) == 16 and gap is not None and gap <= 35,
             'c1_failures': sum(1 for r in recs if r['outcome'] is not None and r['outcome'] != 'SUCCESS'),
             'c1_missing': sum(1 for r in recs if r['outcome'] is None),
             'holdout_failures': sum(1 for h in hold if h['outcome'] is not None and h['outcome'] != 'SUCCESS'),
             'holdout_missing': sum(1 for h in hold if h['outcome'] is None),
             'mean_full_cm': mean('full_cm', okr),
             'by_speed_gap_vs_mpg_pct': {str(sp): (100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr if r['speed'] == sp)
                                                   / max(1, sum(1 for r in okr if r['speed'] == sp))) for sp in SP},
             'window_means_cm': {w: mean(f'{w}_rms_cm', okr) for w in cm.WINDOWS},
             'straight_by_speed_cm': {str(sp): mean('straight_rms_cm', [r for r in okr if r['speed'] == sp]) for sp in SP},
             'scene16_tail30_rms_cm': next((r.get('tail30_rms_cm') for r in recs if r['scene'] == 16), None),
             'max_peak_cm': max((r['peak_cm'] for r in okr), default=None),
             'violations': sum((r['violations'] or 0) for r in okr),
             'turnin20_lag_s': {str(n): r.get('turnin20_lag_s') for n, r in ((r['scene'], r) for r in recs) if n in TURNIN_SCENES},
             'turnin_on_time': all(x is not None and x <= TURNIN_TOL_S + 1e-9 for x in lags),
             'holdout': hold,
             'bc': {x: bcj.get(x) for x in ('selected_epoch', 'epochs_run', 'validation_increment_rmse',
                                            'train_increment_rmse', 'train_samples', 'seed')} if bcj else None}
        if arm != 'R1':
            vs = []
            for n in (1, 2, 3):
                p = OUT / f'val_{arm}_s{k:02d}' / f'v{n}' / 'summary.json'
                s = read(p) if p.exists() else {}
                vs.append({'v': n, 'outcome': s.get('outcome'),
                           'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
                           'peak_cm': 100 * s['peak_m'] if s.get('peak_m') is not None else None})
            e['validation'] = vs
            done = [x for x in vs if x['outcome'] is not None]
            e['v_score_cm'] = (math.inf if any(x['outcome'] != 'SUCCESS' for x in done) else
                               sum(x['full_cm'] for x in done) / 3) if len(done) == 3 else None
        seeds[tag] = e
    r1h = {(h['scene'], h['variant']): h['full_cm'] for h in seeds['R1']['holdout']}
    for tag, e in seeds.items():
        if e['arm'] == 'R1':
            continue
        pr = [(h['full_cm'], r1h[(h['scene'], h['variant'])]) for h in e['holdout']
              if h['outcome'] == 'SUCCESS' and h['full_cm'] is not None and r1h.get((h['scene'], h['variant'])) is not None]
        e['holdout_success'] = sum(h['outcome'] == 'SUCCESS' for h in e['holdout'])
        e['holdout_vs_r1_pct_success_only'] = 100 * sum(a / b - 1 for a, b in pr) / len(pr) if pr else None
    fin = lambda x: None if x is None or math.isinf(x) else x  # +inf (missing seed / failed validation) stored as null
    reading = {}
    for arm in ('M', 'L'):
        es = [seeds[f'{arm}_s{k:02d}'] for k in SEEDS]
        nrun = sum(16 - e['c1_missing'] + 12 - e['holdout_missing'] for e in es)
        fails = sum(e['c1_failures'] + e['holdout_failures'] for e in es)
        gaps = [e['gap_vs_mpg_pct'] if e['scenes_run'] == 16 and e['gap_vs_mpg_pct'] is not None else math.inf for e in es]
        g2 = [e['by_speed_gap_vs_mpg_pct']['2.0'] if e['success'] == 16 else math.inf for e in es]
        if nrun == 0:
            reading[arm] = {'evaluated_runs': 0, 'verdict_robustness': 'NOT_RUN', 'verdict_performance': 'NOT_RUN'}
            continue
        med = statistics.median(gaps); meet = sum(e['meets'] for e in es)
        reading[arm] = {
            'evaluated_runs': nrun, 'failures': fails,
            'verdict_robustness': 'NO_DIVERGENCE' if fails == 0 and nrun == 112 else 'DIVERGENCE_REMAINS',
            'seeds_meeting': meet, 'gaps_pct': [fin(g) for g in gaps], 'median_gap_pct': fin(med),
            'verdict_performance': 'CLEAR_IMPROVEMENT' if meet == 4 else ('PARTIAL' if med <= 35 else 'NO_IMPROVEMENT'),
            'gap_2ms_pct': [fin(g) for g in g2], 'median_gap_2ms_pct': fin(statistics.median(g2)),
            'seeds_turnin_on_time': sum(e['turnin_on_time'] for e in es)}
    reading['L']['paired_vs_M_pct_points'] = {
        f's{k:02d}': {'overall': (seeds[f'L_s{k:02d}']['gap_vs_mpg_pct'] - seeds[f'M_s{k:02d}']['gap_vs_mpg_pct'])
                      if seeds[f'L_s{k:02d}']['success'] == 16 else None,
                      '2.0': (seeds[f'L_s{k:02d}']['by_speed_gap_vs_mpg_pct']['2.0'] - seeds[f'M_s{k:02d}']['by_speed_gap_vs_mpg_pct']['2.0'])
                      if seeds[f'L_s{k:02d}']['success'] == 16 else None} for k in SEEDS}
    pol = [seeds[f'{a}_s{k:02d}'] for a in ('M', 'L') for k in SEEDS]
    usable = [e for e in pol if e.get('v_score_cm') is not None and e['gap_vs_mpg_pct'] is not None and e['scenes_run'] == 16]
    sel = {}
    for arm in ('M', 'L'):
        cand = [e for e in usable if e['arm'] == arm]
        if len(cand) == 4:
            best = min(cand, key=lambda e: e['v_score_cm'])
            sel[arm] = {'selected_seed': best['seed_index'], 'v_score_cm': fin(best['v_score_cm']),
                        'c1_gap_pct': best['gap_vs_mpg_pct'], 'meets': best['meets']}
    rho_v = spearman([e['v_score_cm'] for e in usable], [e['gap_vs_mpg_pct'] for e in usable]) if len(usable) == 8 else None
    rho_off = spearman([e['bc']['validation_increment_rmse'] for e in usable], [e['gap_vs_mpg_pct'] for e in usable]) \
        if len(usable) == 8 else None
    reading['selection'] = {
        'policies': len(usable), 'spearman_v_vs_c1_gap': rho_v, 'spearman_offline_rmse_vs_c1_gap': rho_off,
        'selected': sel,
        'verdict': ('EFFECTIVE' if rho_v is not None and rho_v >= 0.6 and len(sel) == 2 and all(s['meets'] for s in sel.values())
                    else ('NOT_EFFECTIVE' if rho_v is not None else 'NOT_RUN'))}
    teach = []
    for k in range(1, 16):
        d = OUT / f'teacher/t{500 + k}'
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ti = turn_in(d / 'series.csv') if (d / 'series.csv').exists() else None
        teach.append({'run': 500 + k, 'label': s.get('label'), 'outcome': s.get('outcome'),
                      'steering_excursions': s.get('steering_excursions'),
                      'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
                      'peak_cm': 100 * s['peak_m'] if s.get('peak_m') is not None else None, 'turnin20_s': ti})
    data = read(OUT / 'data/data.json') if (OUT / 'data/data.json').exists() else None
    mpg = {'turnin20_s': mpg_turn,
           'straight_by_speed_cm': {str(sp): sum(100 * ref[n]['MPG']['straight_rms_m'] for n in ref if cm.SPEED[n] == sp) / 4 for sp in SP},
           'window_means_cm': {w: sum(100 * ref[n]['MPG'][f'{w}_rms_m'] for n in ref) / 16 for w in cm.WINDOWS},
           'mean_full_cm': sum(100 * ref[n]['MPG']['full_rmse_m'] for n in ref) / 16,
           'F_mean_full_cm': sum(100 * ref[n]['F']['full_rmse_m'] for n in ref) / 16}
    write(OUT / 'comparison.json', {'seeds': seeds, 'mpg_reference': mpg, 'reading': reading, 'teacher_runs': teach,
                                    'data': {k: v for k, v in data.items() if k != 'records'} if data else None,
                                    'conclusion_allowed': False})
    flat = []
    for tag, e in seeds.items():
        f = {'tag': tag, 'arm': e['arm'], 'seed_index': e['seed_index'], 'gap_vs_mpg_pct': e['gap_vs_mpg_pct'],
             'success': e['success'], 'scenes_run': e['scenes_run'], 'c1_failures': e['c1_failures'],
             'holdout_failures': e['holdout_failures'], 'max_peak_cm': e['max_peak_cm'],
             'v_score_cm': fin(e.get('v_score_cm')) if e.get('v_score_cm') is not None else None,
             'offline_rmse': e['bc']['validation_increment_rmse'] if e['bc'] else None}
        for sp, v in e['by_speed_gap_vs_mpg_pct'].items():
            f[f'gap_{sp}'] = v
        for n, v in e['turnin20_lag_s'].items():
            f[f'lag_s{n}'] = v
        flat.append(f)
    for name, recs in (('figure_seeds.csv', flat), ('figure_rows.csv', rows), ('figure_teacher.csv', teach)):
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

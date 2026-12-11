"""Approved R6 package (docs/RL_BC_SELECT_R6_PROTOCOL.md): eight more BC seeds on the R4 M data, the validation set V2
(9 runs: 0.8/1.25/2.0 m/s, scored against frozen MPG), selection of one of the 12 M policies by the lowest V2 score,
C1 + holdout of the selected policy, C1 of the other new seeds, and the R5 L-s04 V2 reference.

Modes: protect, run (stop rules of the protocol), table, close. MATLAB ledger 10800 s, 600 s per process, no retries.
"""
from pathlib import Path
import csv, hashlib, importlib.util, json, math, os, signal, statistics, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
R4 = ROOT / 'results/rl_bc_coverage_r4_20261112'
R5 = ROOT / 'results/rl_bc_turnin_r5_20261113'
C1 = ROOT / 'results/mpc_confirm_c1_20261028/matrix'
OUT = ROOT / 'results/rl_bc_select_r6_20261113'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 10800, 600
PROTECT = ['src', 'init_pfcs18_params.m', 'results/rl_mpg_teacher_r1_20261104', 'results/rl_bc_improve_r2_20261105',
           'results/rl_bc_seed_r3_20261108', 'results/rl_bc_coverage_r4_20261112', 'results/rl_bc_turnin_r5_20261113',
           'results/mpc_confirm_c1_20261028', 'results/mhe_actuator_stage2_20261024/peff_attempt_01',
           'results/frozen_fusion_mhe_evidence_20261021/prepared.mat', 'tests/unified_four_algorithm_20261023',
           'tests/mpc_confirm_c1', 'tests/frozen_fusion_evidence', 'tests/rl_bc_improve_r2', 'tests/rl_bc_seed_r3',
           'tests/rl_bc_coverage_r4', 'tests/rl_bc_turnin_r5', 'docs/MHE_MPC_FREEZE.md',
           'docs/RL_BC_IMPROVE_R2_PROTOCOL.md', 'docs/RL_BC_SEED_R3_PROTOCOL.md', 'docs/RL_BC_COVERAGE_R4_PROTOCOL.md',
           'docs/RL_BC_TURNIN_R5_PROTOCOL.md', 'docs/RL_BC_SELECT_R6_PROTOCOL.md']
HOLD = [4, 9, 14]
OLD = (1, 2, 3, 4)
NEW = tuple(range(5, 13))
SEED = lambda k: 2026090600 + k
V2N = 9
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
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': 'Approve R6',
                                       'protocol': 'docs/RL_BC_SELECT_R6_PROTOCOL.md',
                                       'new_seeds': {k: SEED(k) for k in NEW}, 'candidate_pool': 'M s01-s12',
                                       'mpg_v2_runs': 9, 'bc_trainings': 8, 'v2_runs_new': 72, 'v2_runs_old_low_speed': 24,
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


def policy(tag):
    arm, k = tag.split('_s')
    k = int(k)
    if arm == 'L':
        return R5 / f'bc_L_s{k:02d}' / 'bc_policy.mat'
    return (R4 / f'bc_M_s{k:02d}' / 'bc_policy.mat') if k in OLD else (OUT / f'bc_M_s{k:02d}' / 'bc_policy.mat')


def v2_summary(tag, n):
    """V2 run n of a policy tag: 7..9 of the R4 M seeds and of L-s04 come from the R5 validation runs"""
    arm, k = tag.split('_s')
    k = int(k)
    if n >= 7 and (arm == 'L' or k in OLD):
        p = R5 / f'val_{arm}_s{k:02d}' / f'v{n - 6}' / 'summary.json'
    else:
        p = OUT / f'v2_{tag}' / f'v{n}' / 'summary.json'
    return read(p) if p.exists() else None


def mpg_v2():
    out = []
    for n in range(1, V2N + 1):
        p = OUT / 'mpg_v2' / f'v{n}' / 'summary.json'
        out.append(read(p) if p.exists() else None)
    return out


def v2_score(tag, mpg):
    """mean over the 9 V2 runs of (RL full RMS / MPG full RMS - 1) in %; +inf on any failure; None if incomplete"""
    gaps, g2 = [], []
    for n in range(1, V2N + 1):
        s, m = v2_summary(tag, n), mpg[n - 1]
        if s is None or m is None or m.get('outcome') != 'SUCCESS':
            return None, None, None
        if s.get('outcome') != 'SUCCESS':
            return math.inf, (math.inf if n >= 7 else None), None
        g = 100 * (s['full_rmse_m'] / m['full_rmse_m'] - 1)
        gaps.append(g)
        if n >= 7:
            g2.append(g)
    return sum(gaps) / len(gaps), sum(g2) / len(g2), gaps


def select():
    mpg = mpg_v2()
    if any(m is None or m.get('outcome') != 'SUCCESS' for m in mpg):
        return None, {}
    scores = {}
    for k in OLD + NEW:
        tag = f'M_s{k:02d}'
        if not policy(tag).exists():
            continue
        sc, _, _ = v2_score(tag, mpg)
        if sc is not None:
            scores[tag] = sc
    if not scores:
        return None, scores
    best = min(sorted(scores), key=lambda t: (scores[t], int(t.split('_s')[1])))
    return best, scores


def run():
    src = files(['src'])
    steps, stop = [], ''

    def go(name, expr, extra=None):
        if stop or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or 'BUDGET'}); return None, None
        d, rec = stage(name, expr, CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'outcome': s.get('outcome'), 'termination': s.get('termination'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), **(extra or {}), **rec})
        return d, rec

    def roll(tag, sset, n, v, name):
        if not policy(tag).exists():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': 'NO_POLICY'}); return
        go(name, f"addpath('{q(TEST)}');r6_case('{q(ROOT)}','{q(policy(tag))}','{q(OUT / name)}',\"{sset}\",{n},{max(v, 1)});")

    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
        stop = 'JVM_CHECK_FAILED'
    if not stop:
        d, rec = stage('preflight', f"addpath('{q(TEST)}');r6_preflight('{q(ROOT)}','{q(OUT / 'preflight')}');", 600)
        if not (rec['status'] == 'RETURNED' and 'PREFLIGHT_OK' in (d / 'console.log').read_text(errors='replace')):
            stop = 'PREFLIGHT_FAILED'
        steps.append({'step': 'preflight', 'passed': not stop, **rec})
    for n in range(1, V2N + 1):
        go(f'mpg_v2/v{n}', f"addpath('{q(TEST)}');r6_mpg('{q(ROOT)}','{q(OUT / f'mpg_v2/v{n}')}','v2',{n});")
    mpg_ok = all(m is not None and m.get('outcome') == 'SUCCESS' for m in mpg_v2())
    for k in NEW:
        name = f'bc_M_s{k:02d}'
        if stop or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or 'BUDGET'}); continue
        d, rec = stage(name, f"addpath('{q(ROOT / 'tests/rl_bc_seed_r3')}');r3_bc('{q(ROOT)}','{q(OUT / name)}',"
                             f"'{q(R4 / 'data/teacher_data_M.mat')}',{SEED(k)},'');", 600)
        steps.append({'step': name, 'passed': rec['status'] == 'RETURNED' and (d / 'bc_policy.mat').exists(), **rec})
    for k in NEW:
        for n in range(1, V2N + 1):
            roll(f'M_s{k:02d}', 'v2', n, 0, f'v2_M_s{k:02d}/v{n}')
    for k in OLD:
        for n in range(1, 7):
            roll(f'M_s{k:02d}', 'v2', n, 0, f'v2_M_s{k:02d}/v{n}')
    selected, scores = select() if mpg_ok and not stop else (None, {})
    write(OUT / 'selection.json', {'mpg_v2_complete': mpg_ok, 'scores_pct': {t: (None if math.isinf(v) else v) for t, v in scores.items()},
                                   'failed_policies': [t for t, v in scores.items() if math.isinf(v)],
                                   'selected': selected, 'rule': 'lowest V2 score; ties to the lower seed index',
                                   'selected_before_c1': True, 'conclusion_allowed': False})
    print(f'SELECTED {selected} scores={json.dumps({t: (None if math.isinf(v) else round(v, 2)) for t, v in scores.items()})}', flush=True)
    if not mpg_ok:
        # stop rule: without a complete MPG baseline nothing can be scored; only training and V2 runs are kept
        steps.append({'step': 'after_selection', 'status': 'NOT_STARTED', 'reason': 'MPG_V2_INCOMPLETE'})
    else:
        if selected and int(selected.split('_s')[1]) in NEW:
            for n in range(1, 17):
                roll(selected, 'c1', n, 0, f'roll_{selected}/c1_s{n:02d}')
            for n in HOLD:
                for v in range(1, 5):
                    roll(selected, 'unified', n, v, f'roll_{selected}/hold_s{n:02d}_v{v}')
        for k in NEW:
            tag = f'M_s{k:02d}'
            if tag == selected:
                continue
            for n in range(1, 17):
                roll(tag, 'c1', n, 0, f'roll_{tag}/c1_s{n:02d}')
        for n in range(1, 7):
            roll('L_s04', 'v2', n, 0, f'v2_L_s04/v{n}')
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'mpg_v2_complete': mpg_ok, 'selected': selected,
                                     'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    if not stop:
        table()
        if CAP - used() > 90:
            stage('figures', f"addpath('{q(TEST)}');r6_figures('{q(ROOT)}','{q(OUT)}');", 300)
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def rolldir(tag):
    if tag == 'R1':
        return R1 / 'roll'
    arm, k = tag.split('_s')
    k = int(k)
    if arm == 'L':
        return R5 / f'roll_L_s{k:02d}'
    return R4 / f'roll_M_s{k:02d}' if k in OLD else OUT / f'roll_M_s{k:02d}'


def bcjson(tag):
    if tag == 'R1':
        return R1 / 'bc/bc.json'
    return policy(tag).parent / 'bc.json'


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
    ref = {n: {a: cm.case(a, 'K0', n) for a in ('F', 'MPG')} for n in range(1, 17)}
    mpg = mpg_v2()
    sel = read(OUT / 'selection.json') if (OUT / 'selection.json').exists() else {}
    selected = sel.get('selected')
    tags = ['R1'] + [f'M_s{k:02d}' for k in OLD + NEW] + ['L_s04']
    seeds, rows = {}, []
    for tag in tags:
        base = rolldir(tag)
        recs = []
        for n in range(1, 17):
            d = base / f'c1_s{n:02d}'
            s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
            row = {'tag': tag, 'scene': n, 'speed': cm.SPEED[n], 'path': cm.PATH[n], 'outcome': s.get('outcome'),
                   'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
                   'peak_cm': 100 * s['peak_m'] if s.get('peak_m') is not None else None,
                   'violations': sum((s.get(v) or 0) for v in cm.VIOLATIONS) if s else None,
                   'MPG_full_cm': 100 * ref[n]['MPG']['full_rmse_m'], 'F_full_cm': 100 * ref[n]['F']['full_rmse_m']}
            if (d / 'series.csv').exists():
                for kk, v in cm.windows(d / 'series.csv').items():
                    if kk.endswith('_rms_m'):
                        row[f'{kk[:-6]}_rms_cm'] = 100 * v
            recs.append(row)
        rows += recs
        okr = [r for r in recs if r['full_cm'] is not None]
        succ = sum(r['outcome'] == 'SUCCESS' for r in recs)
        gap = 100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr) / len(okr) if okr else None
        gapF = 100 * sum(r['full_cm'] / r['F_full_cm'] - 1 for r in okr) / len(okr) if okr else None
        mean = lambda key, rr: (sum(r[key] for r in rr if r.get(key) is not None and not math.isnan(r[key])) /
                                max(1, sum(1 for r in rr if r.get(key) is not None and not math.isnan(r[key])))) if rr else None
        hold = []
        for n in HOLD:
            for v in range(1, 5):
                p = base / f'hold_s{n:02d}_v{v}' / 'summary.json'
                s = read(p) if p.exists() else {}
                hold.append({'scene': n, 'variant': v, 'outcome': s.get('outcome'),
                             'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None})
        bcj = read(bcjson(tag)) if bcjson(tag).exists() else None
        e = {'tag': tag, 'scenes_run': len(okr), 'success': succ, 'gap_vs_mpg_pct': gap, 'gap_vs_f_pct': gapF,
             'meets': succ == 16 and len(okr) == 16 and gap is not None and gap <= 35,
             'c1_failures': sum(1 for r in recs if r['outcome'] is not None and r['outcome'] != 'SUCCESS'),
             'mean_full_cm': mean('full_cm', okr),
             'by_speed_gap_vs_mpg_pct': {str(sp): (100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr if r['speed'] == sp)
                                                   / max(1, sum(1 for r in okr if r['speed'] == sp))) for sp in SP},
             'by_speed_gap_vs_f_pct': {str(sp): (100 * sum(r['full_cm'] / r['F_full_cm'] - 1 for r in okr if r['speed'] == sp)
                                                 / max(1, sum(1 for r in okr if r['speed'] == sp))) for sp in SP},
             'window_means_cm': {w: mean(f'{w}_rms_cm', okr) for w in cm.WINDOWS},
             'max_peak_cm': max((r['peak_cm'] for r in okr), default=None),
             'violations': sum((r['violations'] or 0) for r in okr),
             'holdout': hold, 'holdout_success': sum(h['outcome'] == 'SUCCESS' for h in hold),
             'holdout_runs': sum(1 for h in hold if h['outcome'] is not None),
             'offline_rmse': bcj.get('validation_increment_rmse') if bcj else None,
             'bc': {x: bcj.get(x) for x in ('selected_epoch', 'epochs_run', 'validation_increment_rmse', 'seed')} if bcj else None}
        if tag != 'R1':
            sc, sc2, gaps = v2_score(tag, mpg)
            e['v2_score_pct'] = None if sc is None or math.isinf(sc) else sc
            e['v2_failed'] = sc is not None and math.isinf(sc)
            e['v2_score_2ms_pct'] = None if sc2 is None or math.isinf(sc2) else sc2
            e['v2_gaps_pct'] = gaps
            e['v2_runs'] = [(v2_summary(tag, n) or {}).get('outcome') for n in range(1, V2N + 1)]
        seeds[tag] = e
    r1h = {(h['scene'], h['variant']): h['full_cm'] for h in seeds['R1']['holdout']}
    for tag, e in seeds.items():
        pr = [(h['full_cm'], r1h[(h['scene'], h['variant'])]) for h in e['holdout']
              if tag != 'R1' and h['outcome'] == 'SUCCESS' and h['full_cm'] is not None and r1h.get((h['scene'], h['variant']))]
        e['holdout_vs_r1_pct_success_only'] = 100 * sum(a / b - 1 for a, b in pr) / len(pr) if pr else None
    pool = [seeds[f'M_s{k:02d}'] for k in OLD + NEW]
    full = [e for e in pool if e['scenes_run'] == 16]
    useV = [e for e in full if e.get('v2_score_pct') is not None or e.get('v2_failed')]
    big = lambda e, key: math.inf if e.get('v2_failed') else e[key]
    rho_v2 = spearman([big(e, 'v2_score_pct') for e in useV], [e['gap_vs_mpg_pct'] for e in useV]) if len(useV) > 2 else None
    use2 = [e for e in full if e.get('v2_score_2ms_pct') is not None]
    rho_2 = spearman([e['v2_score_2ms_pct'] for e in use2], [e['gap_vs_mpg_pct'] for e in use2]) if len(use2) > 2 else None
    useO = [e for e in full if e.get('offline_rmse') is not None]
    rho_o = spearman([e['offline_rmse'] for e in useO], [e['gap_vs_mpg_pct'] for e in useO]) if len(useO) > 2 else None
    s = seeds.get(selected) if selected else None
    usable = bool(s) and s['success'] == 16 and s['scenes_run'] == 16 and s['gap_vs_mpg_pct'] <= 35 and \
        s['holdout_runs'] == 12 and s['holdout_success'] == 12
    gaps = [e['gap_vs_mpg_pct'] if e['scenes_run'] == 16 else math.inf for e in pool]
    reading = {
        'v2': {'policies': len(useV), 'spearman_v2_vs_c1_gap': rho_v2,
               'verdict': ('EFFECTIVE' if rho_v2 is not None and rho_v2 >= 0.6 else 'NOT_EFFECTIVE') if rho_v2 is not None else 'NOT_RUN',
               'spearman_v2_2ms_only_vs_c1_gap': rho_2, 'policies_2ms': len(use2),
               'spearman_offline_rmse_vs_c1_gap': rho_o, 'policies_offline': len(useO)},
        'selected': {'tag': selected, 'v2_score_pct': s.get('v2_score_pct') if s else None,
                     'c1_gap_vs_mpg_pct': s['gap_vs_mpg_pct'] if s else None, 'c1_gap_vs_f_pct': s['gap_vs_f_pct'] if s else None,
                     'c1_success': s['success'] if s else None, 'holdout_success': s['holdout_success'] if s else None,
                     'holdout_runs': s['holdout_runs'] if s else None,
                     'verdict': 'USABLE' if usable else ('NOT_USABLE' if s else 'NOT_RUN'),
                     'rank_in_pool_by_c1_gap': (sorted([e['gap_vs_mpg_pct'] for e in full]).index(s['gap_vs_mpg_pct']) + 1)
                     if s and s['scenes_run'] == 16 else None, 'pool_with_c1': len(full)},
        'pool': {'seeds': len(pool), 'with_full_c1': len(full), 'median_gap_pct': None if math.isinf(statistics.median(gaps)) else statistics.median(gaps),
                 'seeds_meeting': sum(e['meets'] for e in pool), 'c1_failures': sum(e['c1_failures'] for e in pool),
                 'gaps_pct': {e['tag']: e['gap_vs_mpg_pct'] for e in pool}}}
    write(OUT / 'comparison.json', {'seeds': seeds, 'mpg_v2': [{'v': n + 1, 'outcome': (m or {}).get('outcome'),
                                                                'full_cm': 100 * m['full_rmse_m'] if m and m.get('full_rmse_m') is not None else None}
                                                               for n, m in enumerate(mpg)],
                                    'selection': sel, 'reading': reading,
                                    'mpg_reference': {'mean_full_cm': sum(100 * ref[n]['MPG']['full_rmse_m'] for n in ref) / 16,
                                                      'F_mean_full_cm': sum(100 * ref[n]['F']['full_rmse_m'] for n in ref) / 16},
                                    'conclusion_allowed': False})
    flat = []
    for tag, e in seeds.items():
        f = {'tag': tag, 'gap_vs_mpg_pct': e['gap_vs_mpg_pct'], 'success': e['success'], 'scenes_run': e['scenes_run'],
             'v2_score_pct': e.get('v2_score_pct'), 'v2_failed': int(bool(e.get('v2_failed'))),
             'v2_score_2ms_pct': e.get('v2_score_2ms_pct'), 'offline_rmse': e['offline_rmse'],
             'selected': int(tag == selected), 'max_peak_cm': e['max_peak_cm']}
        for sp, v in e['by_speed_gap_vs_mpg_pct'].items():
            f[f'gap_{sp}'] = v
        flat.append(f)
    for name, recs in (('figure_seeds.csv', flat), ('figure_rows.csv', rows)):
        ks = sorted({k for r in recs for k in r})
        with (OUT / name).open('w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=ks); w.writeheader()
            for r in recs:
                w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in ks})
    print(json.dumps({'reading': reading}, indent=1, default=str), flush=True)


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

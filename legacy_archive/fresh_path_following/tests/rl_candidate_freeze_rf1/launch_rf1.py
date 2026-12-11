"""Approved RF1 package, option B (docs/RL_CANDIDATE_FREEZE_RF1_PROTOCOL.md): freeze criteria for the RL candidate M-s04
(determinism re-train, two-case regression against R4) and the same-protocol comparison of the 2026-09-15 adopted RL
(C1 16 + unified holdout 12 + V2 9). The freeze record itself is written by hand only when both criteria pass.

Modes: protect, run, table, close. MATLAB ledger 2400 s, 600 s per process, no retries.
"""
from pathlib import Path
import csv, hashlib, importlib.util, json, math, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
R4 = ROOT / 'results/rl_bc_coverage_r4_20261112'
R5 = ROOT / 'results/rl_bc_turnin_r5_20261113'
R6 = ROOT / 'results/rl_bc_select_r6_20261113'
C1 = ROOT / 'results/mpc_confirm_c1_20261028/matrix'
OUT = ROOT / 'results/rl_candidate_freeze_rf1_20261115'
POLICY = R4 / 'bc_M_s04/bc_policy.mat'
DATA = R4 / 'data/teacher_data_M.mat'
SEED = 2026090604
ADOPTED_FILE = ROOT / 'results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat'
ADOPTED_SHA = 'd9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 2400, 600
PROTECT = ['src', 'init_pfcs18_params.m', 'results/rl_mpg_teacher_r1_20261104', 'results/rl_bc_coverage_r4_20261112',
           'results/rl_bc_turnin_r5_20261113', 'results/rl_bc_select_r6_20261113', 'results/mpc_confirm_c1_20261028',
           'results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat',
           'tests/unified_four_algorithm_20261023', 'tests/mpc_confirm_c1', 'tests/frozen_fusion_evidence',
           'tests/rl_bc_seed_r3', 'tests/rl_bc_coverage_r4', 'tests/rl_bc_turnin_r5', 'tests/rl_bc_select_r6',
           'docs/MHE_MPC_FREEZE.md', 'docs/RL_FINAL_ADOPTED_RESULT.md', 'docs/RL_BC_COVERAGE_R4_PROTOCOL.md',
           'docs/RL_BC_SELECT_R6_PROTOCOL.md', 'docs/RL_CANDIDATE_FREEZE_RF1_PROTOCOL.md']
HOLD = [4, 9, 14]
REG = (4, 13)
TOL_WEIGHT, TOL_REG = 1e-6, 1e-9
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
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': 'Approve RF1, option B',
                                       'protocol': 'docs/RL_CANDIDATE_FREEZE_RF1_PROTOCOL.md', 'option': 'B',
                                       'candidate_policy': str(POLICY.relative_to(ROOT)), 'adopted_record_modified': False,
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


def csv_numeric(p):
    rows = list(csv.reader(open(p)))
    head, body = rows[0], rows[1:]
    cols = []
    for j, h in enumerate(head):
        try:
            cols.append((h, [float(r[j]) for r in body]))
        except ValueError:
            continue
    return head, cols, len(body)


def regression_compare(new_dir, old_dir):
    out = {'new': os.path.relpath(new_dir, ROOT), 'old': os.path.relpath(old_dir, ROOT)}
    worst = 0.0
    for name in ('truth.csv', 'series.csv'):
        a, b = new_dir / name, old_dir / name
        if not (a.exists() and b.exists()):
            out[name] = {'present': False}; worst = math.inf; continue
        ha, ca, na = csv_numeric(a); hb, cb, nb = csv_numeric(b)
        rec = {'present': True, 'rows': [na, nb], 'header_equal': ha == hb, 'columns': len(ca)}
        if ha != hb or na != nb or len(ca) != len(cb):
            rec['max_abs_diff'] = None; worst = math.inf
        else:
            d = max((abs(x - y) for (_, u), (_, v) in zip(ca, cb) for x, y in zip(u, v)), default=0.0)
            rec['max_abs_diff'] = d; worst = max(worst, d)
        out[name] = rec
    out['max_abs_diff'] = None if math.isinf(worst) else worst
    out['passed'] = not math.isinf(worst) and worst <= TOL_REG
    return out


def run():
    src = files(['src'])
    steps, stop = [], ''
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
        stop = 'JVM_CHECK_FAILED'

    def go(name, expr):
        if stop or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or 'BUDGET'}); return None
        d, rec = stage(name, expr, CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'outcome': s.get('outcome'), 'termination': s.get('termination'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), **rec})
        return d

    go('determinism', f"addpath('{q(ROOT / 'tests/rl_bc_seed_r3')}');r3_bc('{q(ROOT)}','{q(OUT / 'determinism')}',"
                      f"'{q(DATA)}',{SEED},'{q(POLICY)}');")
    for n in REG:
        go(f'regression/c1_s{n:02d}', f"addpath('{q(ROOT / 'tests/rl_bc_coverage_r4')}');r4_case('{q(ROOT)}','{q(POLICY)}',"
                                      f"'{q(OUT / f'regression/c1_s{n:02d}')}',\"c1\",{n},1);")
    plan = [('c1', n, 0, f'adopted/c1_s{n:02d}') for n in range(1, 17)]
    plan += [('unified', n, v, f'adopted/hold_s{n:02d}_v{v}') for n in HOLD for v in range(1, 5)]
    plan += [('v2', n, 0, f'adopted/v2_v{n}') for n in range(1, 10)]
    for sset, n, v, name in plan:
        go(name, f"addpath('{q(TEST)}');rf1_case('{q(ROOT)}',\"ADOPTED\",'{q(OUT / name)}',\"{sset}\",{n},{max(v, 1)});")
    criteria()
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    if not stop:
        table()
        if CAP - used() > 90:
            stage('figures', f"addpath('{q(TEST)}');rf1_figures('{q(ROOT)}','{q(OUT)}');", 300)
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def criteria():
    det = read(OUT / 'determinism/determinism.json') if (OUT / 'determinism/determinism.json').exists() else None
    c1ok = det is not None and det.get('structure_equal') and det.get('max_abs_weight_diff') is not None and \
        det['max_abs_weight_diff'] <= TOL_WEIGHT and det.get('selected_epoch') == det.get('reference_selected_epoch')
    reg = {f'c1_s{n:02d}': regression_compare(OUT / f'regression/c1_s{n:02d}', R4 / f'roll_M_s04/c1_s{n:02d}') for n in REG}
    c2ok = all(r['passed'] for r in reg.values())
    ev = []
    for n in range(1, 17):
        s = read(R4 / f'roll_M_s04/c1_s{n:02d}/summary.json')
        ev.append(s.get('outcome'))
    hv = [read(R4 / f'roll_M_s04/hold_s{n:02d}_v{v}/summary.json').get('outcome') for n in HOLD for v in range(1, 5)]
    c3ok = all(x == 'SUCCESS' for x in ev) and all(x == 'SUCCESS' for x in hv)
    srcmap = files(['src', 'init_pfcs18_params.m'])
    agg = hashlib.sha256(''.join(f'{k}:{v}\n' for k, v in sorted(srcmap.items())).encode()).hexdigest()
    write(OUT / 'src_hashes.json', srcmap)
    inputs = {'policy': {'path': str(POLICY.relative_to(ROOT)), 'sha256': digest(POLICY)},
              'training_data': {'path': str(DATA.relative_to(ROOT)), 'sha256': digest(DATA)},
              'training_script': {'path': 'tests/rl_bc_seed_r3/r3_bc.m', 'sha256': digest(ROOT / 'tests/rl_bc_seed_r3/r3_bc.m')},
              'evaluation_script': {'path': 'tests/rl_bc_coverage_r4/r4_case.m', 'sha256': digest(ROOT / 'tests/rl_bc_coverage_r4/r4_case.m')},
              'bc_report': read(R4 / 'bc_M_s04/bc.json'), 'seed': SEED,
              'adopted_policy': {'path': str(ADOPTED_FILE.relative_to(ROOT)), 'sha256': digest(ADOPTED_FILE),
                                 'expected_sha256': ADOPTED_SHA},
              'src': {'files': len(srcmap), 'aggregate_sha256': agg,
                      'aggregate_rule': "sha256 of the sorted lines 'relative_path:file_sha256\\n' (stat-based walk, src/ and init_pfcs18_params.m)",
                      'shared_rl_files': sum(1 for k in srcmap if k.startswith('src/+shared_rl/'))}}
    write(OUT / 'freeze_inputs.json', inputs)
    res = {'criterion_1_determinism': {'passed': bool(c1ok), 'detail': det},
           'criterion_2_regression': {'passed': c2ok, 'detail': reg},
           'criterion_3_evidence': {'passed': c3ok, 'c1': ev, 'holdout': hv},
           'all_passed': bool(c1ok and c2ok and c3ok), 'freeze_record_allowed': bool(c1ok and c2ok and c3ok),
           'conclusion_allowed': False}
    write(OUT / 'criteria.json', res)
    print('CRITERIA ' + json.dumps({k: v['passed'] for k, v in res.items() if isinstance(v, dict)} | {'all': res['all_passed']}), flush=True)


def table():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    SP = (.8, 1.0, 1.25, 2.0)
    ref = {n: {a: cm.case(a, 'K0', n) for a in ('F', 'MPG')} for n in range(1, 17)}
    bases = {'ADOPTED': OUT / 'adopted', 'M_s04': R4 / 'roll_M_s04', 'R1': R1 / 'roll'}
    arms, rows = {}, []
    for tag, base in bases.items():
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
        okr = [r for r in recs if r['full_cm'] is not None and r['outcome'] == 'SUCCESS']
        mean = lambda key, rr: sum(r[key] for r in rr if r.get(key) is not None) / max(1, sum(1 for r in rr if r.get(key) is not None))
        hold = []
        for n in HOLD:
            for v in range(1, 5):
                p = base / f'hold_s{n:02d}_v{v}' / 'summary.json'
                s = read(p) if p.exists() else {}
                hold.append({'scene': n, 'variant': v, 'outcome': s.get('outcome'),
                             'full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None})
        arms[tag] = {
            'c1_success': sum(r['outcome'] == 'SUCCESS' for r in recs), 'c1_runs': sum(r['outcome'] is not None for r in recs),
            'gap_vs_mpg_pct': 100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr) / len(okr) if okr else None,
            'gap_vs_f_pct': 100 * sum(r['full_cm'] / r['F_full_cm'] - 1 for r in okr) / len(okr) if okr else None,
            'mean_full_cm': mean('full_cm', okr),
            'by_speed_gap_vs_mpg_pct': {str(sp): (100 * sum(r['full_cm'] / r['MPG_full_cm'] - 1 for r in okr if r['speed'] == sp) /
                                                  max(1, sum(1 for r in okr if r['speed'] == sp))) for sp in SP},
            'by_speed_gap_vs_f_pct': {str(sp): (100 * sum(r['full_cm'] / r['F_full_cm'] - 1 for r in okr if r['speed'] == sp) /
                                                max(1, sum(1 for r in okr if r['speed'] == sp))) for sp in SP},
            'window_means_cm': {w: mean(f'{w}_rms_cm', okr) for w in cm.WINDOWS},
            'max_peak_cm': max((r['peak_cm'] for r in okr), default=None),
            'violations': sum((r['violations'] or 0) for r in recs),
            'holdout': hold, 'holdout_success': sum(h['outcome'] == 'SUCCESS' for h in hold),
            'holdout_mean_cm': mean('full_cm', [h for h in hold if h['outcome'] == 'SUCCESS'])}
    # V2 against the R6 MPG baseline
    mpg = [read(R6 / f'mpg_v2/v{n}/summary.json') for n in range(1, 10)]
    def v2(tag):
        gaps = []
        for n in range(1, 10):
            if tag == 'ADOPTED':
                p = OUT / f'adopted/v2_v{n}/summary.json'
            else:
                p = (R5 / f'val_M_s04/v{n - 6}/summary.json') if n >= 7 else (R6 / f'v2_M_s04/v{n}/summary.json')
            s = read(p) if p.exists() else None
            if s is None:
                return None, None
            if s.get('outcome') != 'SUCCESS':
                return math.inf, None
            gaps.append(100 * (s['full_rmse_m'] / mpg[n - 1]['full_rmse_m'] - 1))
        return sum(gaps) / 9, gaps
    for tag in ('ADOPTED', 'M_s04'):
        sc, gaps = v2(tag)
        arms[tag]['v2_score_pct'] = None if sc is None or math.isinf(sc) else sc
        arms[tag]['v2_failed'] = sc is not None and math.isinf(sc)
        arms[tag]['v2_gaps_pct'] = gaps
    r1h = {(h['scene'], h['variant']): h['full_cm'] for h in arms['R1']['holdout']}
    for tag in ('ADOPTED', 'M_s04'):
        pr = [(h['full_cm'], r1h[(h['scene'], h['variant'])]) for h in arms[tag]['holdout']
              if h['outcome'] == 'SUCCESS' and h['full_cm'] is not None and r1h.get((h['scene'], h['variant']))]
        arms[tag]['holdout_vs_r1_pct'] = 100 * sum(a / b - 1 for a, b in pr) / len(pr) if pr else None
    ah = {(h['scene'], h['variant']): h for h in arms['ADOPTED']['holdout']}
    mh = {(h['scene'], h['variant']): h for h in arms['M_s04']['holdout']}
    pairs = [(mh[k]['full_cm'], ah[k]['full_cm']) for k in mh if mh[k]['outcome'] == 'SUCCESS' and ah.get(k, {}).get('outcome') == 'SUCCESS']
    ac = {r['scene']: r for r in rows if r['tag'] == 'ADOPTED'}
    mc = {r['scene']: r for r in rows if r['tag'] == 'M_s04'}
    c1p = [(mc[n]['full_cm'], ac[n]['full_cm']) for n in range(1, 17)
           if mc[n]['outcome'] == 'SUCCESS' and ac[n]['outcome'] == 'SUCCESS']
    head = {'c1_m_vs_adopted_pct': 100 * sum(a / b - 1 for a, b in c1p) / len(c1p) if c1p else None, 'c1_pairs': len(c1p),
            'c1_m_better_scenes': sum(1 for a, b in c1p if a < b),
            'holdout_m_vs_adopted_pct': 100 * sum(a / b - 1 for a, b in pairs) / len(pairs) if pairs else None,
            'holdout_pairs': len(pairs), 'holdout_m_better_runs': sum(1 for a, b in pairs if a < b)}
    crit = read(OUT / 'criteria.json') if (OUT / 'criteria.json').exists() else None
    write(OUT / 'comparison.json', {'arms': arms, 'head_to_head': head, 'criteria': {k: v['passed'] for k, v in crit.items()
                                                                                       if isinstance(v, dict)} if crit else None,
                                    'mpg_reference': {'mean_full_cm': sum(100 * ref[n]['MPG']['full_rmse_m'] for n in ref) / 16,
                                                      'F_mean_full_cm': sum(100 * ref[n]['F']['full_rmse_m'] for n in ref) / 16},
                                    'conclusion_allowed': False})
    ks = sorted({k for r in rows for k in r})
    with (OUT / 'figure_rows.csv').open('w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=ks); w.writeheader()
        for r in rows:
            w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in ks})
    hold_rows = [{'scene': h['scene'], 'variant': h['variant'], **{f'{t}_full_cm': next(x['full_cm'] for x in arms[t]['holdout']
                  if (x['scene'], x['variant']) == (h['scene'], h['variant'])) for t in ('ADOPTED', 'M_s04', 'R1')}}
                 for h in arms['M_s04']['holdout']]
    ks = sorted({k for r in hold_rows for k in r})
    with (OUT / 'figure_holdout.csv').open('w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=ks); w.writeheader()
        for r in hold_rows:
            w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in ks})
    print(json.dumps({'arms': {t: {k: v for k, v in a.items() if k not in ('holdout', 'v2_gaps_pct')} for t, a in arms.items()},
                      'head_to_head': head}, indent=1, default=str), flush=True)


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

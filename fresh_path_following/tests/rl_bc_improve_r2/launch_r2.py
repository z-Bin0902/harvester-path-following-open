"""Approved R2 package (docs/RL_BC_IMPROVE_R2_PROTOCOL.md): 20 new frozen-MPG teacher runs, BC-E (R1 data, epoch cap
400) and BC-D (R1 + new teacher data, epoch cap 400), closed-loop evaluation on C1 and the unified holdout.

Modes: protect, run (JVM, teacher, data, BC, 56 evaluation runs, table, figures; stop rules of the protocol),
close. MATLAB ledger 7200 s, 600 s per process, no retries.
"""
from pathlib import Path
import csv, hashlib, importlib.util, json, math, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
OUT = ROOT / 'results/rl_bc_improve_r2_20261105'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 7200, 600
PROTECT = ['src', 'init_pfcs18_params.m', 'results/rl_mpg_teacher_r1_20261104', 'results/mpc_confirm_c1_20261028',
           'results/mhe_actuator_stage2_20261024/peff_attempt_01', 'results/frozen_fusion_mhe_evidence_20261021/prepared.mat',
           'tests/unified_four_algorithm_20261023', 'tests/mpc_confirm_c1', 'tests/frozen_fusion_evidence',
           'docs/MHE_MPC_FREEZE.md', 'docs/RL_BC_IMPROVE_R2_PROTOCOL.md']
HOLD = [4, 9, 14]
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
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': '批准 R2',
                                       'protocol': 'docs/RL_BC_IMPROVE_R2_PROTOCOL.md', 'teacher_runs': 20,
                                       'evaluation_runs': 56, 'bc_epochs_cap_override': {'from': 100, 'to': 400},
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'src_changed': [], 'default_policy_replaced': False, 'conclusion_allowed': False})
    snap = files(PROTECT)
    write(OUT / 'protected_before.json', snap)
    # J1 freeze hash list supplement: the 91 src/+shared_rl files missed by the J1 directory walk
    shared = {k: v for k, v in files(['src/+shared_rl']).items()}
    j1 = read(ROOT / 'results/mhe_mpc_freeze_j1_20261104/src_hashes.json')
    c3 = read(ROOT / 'results/rl_critic_diag_c3_20261104/protected_before.json')
    c4 = read(ROOT / 'results/rl_critic_data_c4_20261105/protected_before.json')
    pick = lambda d: {k: v for k, v in d.items() if k.startswith('src/+shared_rl/')}
    rest = {k: v for k, v in files(['src', 'init_pfcs18_params.m']).items() if not k.startswith('src/+shared_rl/')}
    write(OUT / 'j1_shared_rl_supplement.json', {
        'reason': 'J1 src_hashes.json (229 files) omitted src/+shared_rl: the Python directory walk treated it as a '
                  'non-directory entry on this volume. Supplement taken with a stat-based walk.',
        'files': len(shared), 'hashes': shared,
        'j1_listed_shared_rl_files': len(pick(j1)),
        'equal_to_c3_before_snapshot': pick(c3) == shared, 'equal_to_c4_before_snapshot': pick(c4) == shared,
        'other_src_files_equal_to_j1_list': rest == j1, 'other_src_files': len(rest), 'j1_files': len(j1)})
    print(f'PROTECT files={len(snap)} shared_rl={len(shared)} rest_equal_j1={rest == j1}', flush=True)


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
    steps, stop = [], ''
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
        stop = 'JVM_CHECK_FAILED'
    for k in range(1, 21):
        name = f'teacher/t{200 + k:03d}'
        if stop or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or 'BUDGET'}); continue
        d, rec = stage(name, f"addpath('{q(TEST)}');r2_teacher('{q(ROOT)}','{q(OUT / name)}',{k});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'path_id': s.get('path_id'), 'speed_mps': s.get('speed_mps'),
                      'outcome': s.get('outcome'), 'steering_excursions': s.get('steering_excursions'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), **rec})
    arms = {}
    if not stop and budget_ok():
        d, rec = stage('data', f"addpath('{q(TEST)}');r2_data('{q(ROOT)}','{q(R1 / 'data')}','{q(OUT / 'teacher')}',"
                               f"'{q(OUT / 'data')}');", 600)
        ok = rec['status'] == 'RETURNED' and (d / 'teacher_data_D.mat').exists()
        steps.append({'step': 'data', 'passed': ok, **rec})
        arms['D'] = ok
    for arm, data in (('E', R1 / 'data/teacher_data.mat'), ('D', OUT / 'data/teacher_data_D.mat')):
        if stop or (arm == 'D' and not arms.get('D')) or not budget_ok():
            steps.append({'step': f'bc_{arm}', 'status': 'NOT_STARTED', 'reason': stop or 'NO_DATA_OR_BUDGET'})
            arms[arm] = False; continue
        d, rec = stage(f'bc_{arm}', f"addpath('{q(TEST)}');r2_bc('{q(ROOT)}','{q(OUT / f'bc_{arm}')}','{q(data)}');", 600)
        arms[arm] = rec['status'] == 'RETURNED' and (d / 'bc_policy.mat').exists()
        steps.append({'step': f'bc_{arm}', 'passed': arms[arm], **rec})
    plan = [(a, 'c1', n, 0, f'roll_{a}/c1_s{n:02d}') for a in ('E', 'D') for n in range(1, 17)]
    plan += [(a, 'unified', n, v, f'roll_{a}/hold_s{n:02d}_v{v}') for a in ('E', 'D') for n in HOLD for v in range(1, 5)]
    for arm, sset, n, v, name in plan:
        if stop or not arms.get(arm) or not budget_ok():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop or ('BUDGET' if arms.get(arm) else 'NO_POLICY')})
            continue
        policy = OUT / f'bc_{arm}' / 'bc_policy.mat'
        d, rec = stage(name, f"addpath('{q(TEST)}');r2_case('{q(ROOT)}','{q(policy)}','{q(OUT / name)}',"
                             f"\"{sset}\",{n},{max(v, 1)});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'passed': rec['status'] == 'RETURNED' and s.get('passed') is True,
                      'termination': s.get('termination'), 'outcome': s.get('outcome'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), **rec})
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    if not stop:
        table()
        if CAP - used() > 90:
            d, rec = stage('figures', f"addpath('{q(TEST)}');r2_figures('{q(ROOT)}','{q(OUT)}');", 300)
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def table():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    roll = {'R1': R1 / 'roll', 'E': OUT / 'roll_E', 'D': OUT / 'roll_D'}
    rows = []
    for n in range(1, 17):
        row = {'scene': n, 'speed': cm.SPEED[n], 'path': cm.PATH[n]}
        for a, base in roll.items():
            d = base / f'c1_s{n:02d}'
            s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
            row[f'{a}_outcome'] = s.get('outcome')
            row[f'{a}_full_cm'] = 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None
            row[f'{a}_peak_cm'] = 100 * s['peak_m'] if s.get('peak_m') is not None else None
            row[f'{a}_violations'] = sum((s.get(v) or 0) for v in cm.VIOLATIONS) if s else None
            if (d / 'series.csv').exists():
                for k, v in cm.windows(d / 'series.csv').items():
                    if k.endswith('_rms_m'):
                        row[f'{a}_{k[:-2]}_cm'] = 100 * v
        for arm in ('F', 'FG', 'MPG'):
            c = cm.case(arm, 'K0', n)
            row[f'{arm}_full_cm'] = 100 * c['full_rmse_m']
            row[f'{arm}_peak_cm'] = 100 * c['peak_m']
            for w in cm.WINDOWS:
                row[f'{arm}_{w}_rms_cm'] = 100 * c[f'{w}_rms_m']
        rows.append(row)
    arms = {}
    for a in roll:
        ok = [r for r in rows if r[f'{a}_full_cm'] is not None]
        mean = lambda k: sum(r[k] for r in ok) / len(ok) if ok else None
        gap = lambda ref: 100 * sum(r[f'{a}_full_cm'] / r[f'{ref}_full_cm'] - 1 for r in ok) / len(ok) if ok else None
        succ = sum(r[f'{a}_outcome'] == 'SUCCESS' for r in rows)
        g = gap('MPG')
        tier = 'NO_CLEAR_IMPROVEMENT'
        if succ == 16 and g is not None and g <= 10:
            tier = 'CLOSE_TO_TEACHER'
        elif succ == 16 and g is not None and g <= 35:
            tier = 'CLEAR_IMPROVEMENT'
        arms[a] = {'scenes_run': len(ok), 'success': succ, 'mean_full_cm': mean(f'{a}_full_cm'),
                   'gap_vs_mpg_pct': g, 'gap_vs_f_pct': gap('F'), 'gap_vs_fg_pct': gap('FG'),
                   'max_peak_cm': max((r[f'{a}_peak_cm'] for r in ok), default=None),
                   'violations': sum((r[f'{a}_violations'] or 0) for r in ok),
                   'window_means_cm': {w: mean(f'{a}_{w}_rms_cm') for w in cm.WINDOWS},
                   'by_speed_gap_vs_mpg_pct': {str(sp): (100 * sum(r[f'{a}_full_cm'] / r['MPG_full_cm'] - 1 for r in ok if r['speed'] == sp)
                                                         / max(1, sum(1 for r in ok if r['speed'] == sp))) for sp in (.8, 1.0, 1.25, 2.0)},
                   'tier': tier if a != 'R1' else 'REFERENCE'}
    ref = {'MPG': {'mean_full_cm': sum(r['MPG_full_cm'] for r in rows) / 16,
                   'window_means_cm': {w: sum(r[f'MPG_{w}_rms_cm'] for r in rows) / 16 for w in cm.WINDOWS}},
           'F': {'mean_full_cm': sum(r['F_full_cm'] for r in rows) / 16},
           'FG': {'mean_full_cm': sum(r['FG_full_cm'] for r in rows) / 16}}
    hold = []
    for n in HOLD:
        for v in range(1, 5):
            h = {'scene': n, 'variant': v}
            for a, base in roll.items():
                p = base / f'hold_s{n:02d}_v{v}' / 'summary.json'
                s = read(p) if p.exists() else {}
                h[f'{a}_outcome'] = s.get('outcome')
                h[f'{a}_full_cm'] = 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None
            hold.append(h)
    for a in ('E', 'D'):
        pairs = [h for h in hold if h[f'{a}_full_cm'] is not None and h['R1_full_cm'] is not None]
        arms[a]['holdout_vs_r1_pct'] = 100 * sum(h[f'{a}_full_cm'] / h['R1_full_cm'] - 1 for h in pairs) / len(pairs) if pairs else None
        arms[a]['holdout_success'] = sum(h[f'{a}_outcome'] == 'SUCCESS' for h in hold)
        bc = OUT / f'bc_{a}' / 'bc.json'
        arms[a]['bc'] = read(bc) if bc.exists() else None
    arms['R1']['bc'] = read(R1 / 'bc/bc.json')
    data = read(OUT / 'data/data.json') if (OUT / 'data/data.json').exists() else None
    reading = {'E': arms['E']['tier'], 'D': arms['D']['tier'],
               'epochs_effect_pct_points': (arms['E']['gap_vs_mpg_pct'] - arms['R1']['gap_vs_mpg_pct'])
               if arms['E']['gap_vs_mpg_pct'] is not None else None,
               'data_effect_pct_points': (arms['D']['gap_vs_mpg_pct'] - arms['E']['gap_vs_mpg_pct'])
               if arms['D']['gap_vs_mpg_pct'] is not None and arms['E']['gap_vs_mpg_pct'] is not None else None}
    write(OUT / 'comparison.json', {'arms': arms, 'reference': ref, 'rows': rows, 'holdout': hold,
                                    'teacher_data': {k: data[k] for k in ('used_runs', 'r1_train_samples', 'new_samples',
                                                                          'train_samples', 'holdout_samples')} if data else None,
                                    'reading': reading, 'conclusion_allowed': False})
    for name, recs in (('figure_rows.csv', rows), ('figure_holdout.csv', hold)):
        keys = sorted({k for r in recs for k in r})
        with (OUT / name).open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
            for r in recs:
                w.writerow({k: ('' if r.get(k) is None else r.get(k)) for k in keys})
    print(json.dumps({'arms': {a: {k: v for k, v in s.items() if k not in ('bc',)} for a, s in arms.items()},
                      'reading': reading}, indent=1), flush=True)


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

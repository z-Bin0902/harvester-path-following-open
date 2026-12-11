"""Approved R1 package (docs/RL_MPG_TEACHER_R1_PROTOCOL.md): MPG-teacher BC Actor and Critic policy evaluation.

Modes: protect, run (JVM, data gate, BC, 76 closed-loop runs, critic, figures; stop rules of the protocol),
table (C1 comparison with the C1 metrics), close. MATLAB ledger 7200 s, 600 s per process, no retries.
"""
from pathlib import Path
import hashlib, importlib.util, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/rl_mpg_teacher_r1_20261104'
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 7200, 600
PROTECT = ['src', 'docs', 'tests', 'init_pfcs18_params.m', 'results/mpc_confirm_c1_20261028',
           'results/mpc_weight_schedule_s1_20261027', 'results/mhe_actuator_stage5h_20261026',
           'results/rl_unified_compare_20261027', 'results/rl_td3_preview_training/small_joint_20260914_212745_527',
           'results/fusion_td3_frozen_critic_training/train_20260928_084108_227']
TRAIN = [1, 2, 3, 5, 6, 7, 8, 10, 11, 12, 13, 15]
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


def files(tops):
    out = {}
    for top in tops:
        base = ROOT / top
        for p in ([base] if base.is_file() else sorted(base.rglob('*'))):
            if p.is_file() and p.name != '.DS_Store' and not str(p).startswith(str(TEST)) and 'slprj' not in p.parts:
                out[str(p.relative_to(ROOT))] = digest(p)
    return out


def protect():
    OUT.mkdir()
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': '批准 R1',
                                       'revokes_20260915_no_training_for_this_package': True,
                                       'default_policy_replaced': False, 'protocol': 'docs/RL_MPG_TEACHER_R1_PROTOCOL.md',
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'src_changed': [], 'conclusion_allowed': False})
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files(PROTECT), f, indent=0)
    print('PROTECT done', flush=True)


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


def run():
    src = files(['src'])
    steps, stop = [], ''
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
        stop = 'JVM_CHECK_FAILED'
    if not stop:
        d, rec = stage('data', f"addpath('{q(TEST)}');r1_data('{q(ROOT)}','{q(OUT / 'data')}');", 600)
        s = read(d / 'data.json') if (d / 'data.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and (s.get('observation_gate') or {}).get('passed') is True and \
            (s.get('teacher') or {}).get('passed') is True
        steps.append({'step': 'data', 'passed': ok, **rec})
        if not ok:
            stop = 'DATA_GATE_FAILED'
    if not stop:
        d, rec = stage('bc', f"addpath('{q(TEST)}');r1_bc('{q(ROOT)}','{q(OUT / 'bc')}','{q(OUT / 'data')}');", 600)
        ok = rec['status'] == 'RETURNED' and (d / 'bc_policy.mat').exists()
        steps.append({'step': 'bc', 'passed': ok, **rec})
        if not ok:
            stop = 'BC_FAILED'
    policy = OUT / 'bc' / 'bc_policy.mat'
    plan = [('c1', n, 0, f'roll/c1_s{n:02d}') for n in range(1, 17)]
    plan += [('unified', n, v, f'roll/hold_s{n:02d}_v{v}') for n in HOLD for v in range(1, 5)]
    plan += [('unified', n, v, f'roll/train_s{n:02d}_v{v}') for n in TRAIN for v in range(1, 5)]
    for sset, n, v, name in plan:
        if stop:
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop}); continue
        if CAP - used() < 600 + 900:
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': 'BUDGET'}); continue
        d, rec = stage(name, f"addpath('{q(TEST)}');r1_case('{q(ROOT)}','{q(policy)}','{q(OUT / name)}',"
                             f"\"{sset}\",{n},{max(v, 1)});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        steps.append({'step': name, 'passed': rec['status'] == 'RETURNED' and s.get('passed') is True,
                      'termination': s.get('termination'), 'complete': s.get('complete'),
                      'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'), 'outcome': s.get('outcome'), **rec})
    if not stop:
        d, rec = stage('critic', f"addpath('{q(TEST)}');r1_critic('{q(ROOT)}','{q(OUT / 'critic')}','{q(policy)}',"
                                 f"'{q(OUT / 'roll')}');", 900)
        steps.append({'step': 'critic', 'passed': rec['status'] == 'RETURNED', **rec})
        d, rec = stage('figures', f"addpath('{q(TEST)}');r1_figures('{q(ROOT)}','{q(OUT / 'roll')}');", 300)
        steps.append({'step': 'figures', 'passed': rec['status'] == 'RETURNED', **rec})
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def table():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    rows = []
    for n in range(1, 17):
        d = OUT / f'roll/c1_s{n:02d}'
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        row = {'scene': n, 'speed': cm.SPEED[n], 'path': cm.PATH[n], 'rl_outcome': s.get('outcome'),
               'rl_full_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
               'rl_peak_cm': 100 * s['peak_m'] if s.get('peak_m') is not None else None,
               'rl_violations': sum((s.get(v) or 0) for v in cm.VIOLATIONS) if s else None}
        if (d / 'series.csv').exists():
            row.update({'rl_' + k.replace('_m', '_cm'): 100 * v for k, v in cm.windows(d / 'series.csv').items()
                        if k.endswith('_rms_m')})
        for arm in ('F', 'FG', 'MPG'):
            c = cm.case(arm, 'K0', n)
            row[f'{arm.lower()}_full_cm'] = 100 * c['full_rmse_m']
            row[f'{arm.lower()}_peak_cm'] = 100 * c['peak_m']
            for w in cm.WINDOWS:
                row[f'{arm.lower()}_{w}_rms_cm'] = 100 * c[f'{w}_rms_m']
        rows.append(row)
    ok = [r for r in rows if r['rl_full_cm'] is not None]
    mean = lambda k: sum(r[k] for r in ok) / len(ok) if ok else float('nan')
    rel = lambda a, b: 100 * sum(r[a] / r[b] - 1 for r in ok) / len(ok) if ok else float('nan')
    summ = {'scenes_run': len(ok), 'rl_success': sum(r['rl_outcome'] == 'SUCCESS' for r in ok),
            'mean_full_cm': {k: mean(f'{k}_full_cm') for k in ('rl', 'f', 'fg', 'mpg')},
            'rl_vs_f_pct': rel('rl_full_cm', 'f_full_cm'), 'rl_vs_fg_pct': rel('rl_full_cm', 'fg_full_cm'),
            'rl_vs_mpg_pct': rel('rl_full_cm', 'mpg_full_cm'),
            'window_means_cm': {f'{a}_{w}': mean(f'{a}_{w}_rms_cm') for a in ('rl', 'f', 'fg', 'mpg') for w in cm.WINDOWS},
            'by_speed_rl_vs_mpg_pct': {str(sp): (100 * sum(r['rl_full_cm'] / r['mpg_full_cm'] - 1 for r in ok if r['speed'] == sp)
                                                 / max(1, sum(1 for r in ok if r['speed'] == sp))) for sp in (.8, 1.0, 1.25, 2.0)}}
    # holdout default start vs the RL-U frozen RL (unified scenes 4, 9, 14)
    summ['holdout_v1_vs_frozen_rl'] = {}
    for n in HOLD:
        a = OUT / f'roll/hold_s{n:02d}_v1/summary.json'; b = ROOT / f'results/rl_unified_compare_20261027/matrix/rl_s{n:02d}/summary.json'
        if a.exists() and b.exists():
            sa, sb = read(a), read(b)
            summ['holdout_v1_vs_frozen_rl'][n] = {'bc_full_cm': 100 * sa['full_rmse_m'], 'frozen_rl_full_cm': 100 * sb['full_rmse_m']}
    write(OUT / 'c1_comparison.json', {'rows': rows, 'summary': summ, 'conclusion_allowed': False})
    print(json.dumps(summ, indent=1))


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'expected_changed': [],
                                         'passed': changed == [], 'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'table': table, 'close': close}[sys.argv[1]]()

"""Approved H1 package (docs/PLANT_SOLVER_H1_PROTOCOL.md): rerun mp5h_k3_s16 and f_k3_s16 with other solvers.

Modes: protect (hash snapshot, before the src edit), run (reg, then four solver reruns), table (comparison with C1
using the C1 window metrics), close (protected check). MATLAB ledger capped at 1800 s, 600 s per run, no retries.
"""
from pathlib import Path
import hashlib, importlib.util, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
OUT = ROOT / 'results/plant_solver_h1_20261104'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 1800, 600
PROTECT = ['src', 'docs', 'tests', 'init_pfcs18_params.m', 'results/mpc_confirm_c1_20261028']
EXPECTED_CHANGED = ['src/fixed_mpc_scenario_runner.m']
RUNS = [('reg', 'f_k3_s16', '', 0.01), ('mp5h_ode15s_1ms', 'mp5h_k3_s16', 'ode15s', 0.001),
        ('f_ode15s_1ms', 'f_k3_s16', 'ode15s', 0.001), ('mp5h_ode45', 'mp5h_k3_s16', 'ode45', 0.01),
        ('f_ode45', 'f_k3_s16', 'ode45', 0.01)]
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
            if p.is_file() and p.name != '.DS_Store' and not str(p).startswith(str(TEST)):
                out[str(p.relative_to(ROOT))] = digest(p)
    return out


def protect():
    OUT.mkdir()
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': '好，那你直接换求解器重新跑',
                                       'protocol': 'docs/PLANT_SOLVER_H1_PROTOCOL.md', 'runs': [r[0] for r in RUNS],
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'src_changed': EXPECTED_CHANGED, 'plant_equations_changed': False,
                                       'training': False, 'conclusion_allowed': False})
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files(PROTECT), f, indent=0)
    print('PROTECT done', flush=True)


def stage(name, expr, limit):
    limit = min(limit, CAP - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    d = OUT / name
    d.mkdir()
    rec = {'started_unix': time.time(), 'wall_limit_seconds': limit, 'status': 'RESERVED_NO_RETRY'}
    write(d / 'attempt.json', rec)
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
    rec.update(exit_code=proc.returncode, timed_out=timed_out, elapsed_seconds=elapsed,
               status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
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
    for step, name, solver, ms in RUNS:
        if stop:
            steps.append({'step': step, 'status': 'NOT_STARTED', 'reason': stop}); continue
        if CAP - used() < 120:
            steps.append({'step': step, 'status': 'NOT_STARTED', 'reason': 'BUDGET'}); continue
        d, rec = stage(step, f"addpath('{q(TEST)}');h1_case('{q(ROOT)}','{q(C1)}','{q(OUT / step)}','{name}',"
                             f"\"{solver}\",{ms});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': step, 'case': name, 'solver': solver or 'ode15s(default)', 'max_step_s': ms,
                      'passed': ok, 'comparison': s.get('comparison'), 'steering': s.get('steering'),
                      'outcome': s.get('outcome'), 'peak_m': s.get('peak_m'), 'full_rmse_m': s.get('full_rmse_m'),
                      **rec})
        if step == 'reg' and not ok:
            stop = 'REG_NOT_IDENTICAL'
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def table():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    rows = []
    cases = [('C1', 'mp5h_k3_s16', C1 / 'matrix/mp5h_k3_s16'), ('C1', 'f_k3_s16', C1 / 'matrix/f_k3_s16')]
    cases += [(step, name, OUT / step) for step, name, _, _ in RUNS]
    for label, name, d in cases:
        p = d / 'summary.json'
        if not p.exists():
            rows.append({'run': label, 'case': name, 'status': 'MISSING'}); continue
        s = read(p)
        row = {'run': label, 'case': name, 'status': s.get('execution_status'), 'outcome': s.get('outcome'),
               'peak_cm': 100 * s['peak_m'] if s.get('peak_m') is not None else None,
               'full_rms_cm': 100 * s['full_rmse_m'] if s.get('full_rmse_m') is not None else None,
               'fault': s.get('fault_count'), 'fallback': s.get('fallback_count'),
               'violations': sum((s.get(v) or 0) for v in cm.VIOLATIONS), 'retry_ticks': s.get('retry_ticks'),
               'steering': s.get('steering'), 'wall_s': s.get('wall_seconds'), 'safe_c1_rule': None}
        if (d / 'series.csv').exists():
            w = cm.windows(d / 'series.csv')
            row.update({k.replace('_m', '_cm'): 100 * v for k, v in w.items() if k.endswith('_rms_m')})
            row['safe_c1_rule'] = cm.safe({'execution_status': s.get('execution_status'), 'outcome': s.get('outcome'),
                                           'fault_count': s.get('fault_count'), 'fallback_count': s.get('fallback_count'),
                                           'violations': row['violations']})
        rows.append(row)
    write(OUT / 'comparison.json', rows)
    for r in rows:
        print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items() if k != 'steering'},
              {k: (round(v, 3) if isinstance(v, float) else v) for k, v in (r.get('steering') or {}).items()})


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'expected_changed': EXPECTED_CHANGED,
                                         'passed': changed == EXPECTED_CHANGED, 'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'table': table, 'close': close}[sys.argv[1]]()

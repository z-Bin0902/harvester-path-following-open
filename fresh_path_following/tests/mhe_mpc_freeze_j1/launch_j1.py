"""Approved J1 package (docs/MHE_MPC_FREEZE_J1_PROTOCOL.md): freeze the C1 MPG configuration of MHE-MPC.

Modes: protect (hash snapshot), run (JVM check, config extraction, 2 regressions), criteria (C1 gate with the H1
replacement of mp5h_k3_s16), hashes (src and Plant parameter hashes at freeze), close (protected check).
MATLAB ledger capped at 600 s, 600 s per run, no retries.
"""
from pathlib import Path
import hashlib, importlib.util, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
H1 = ROOT / 'results/plant_solver_h1_20261104'
OUT = ROOT / 'results/mhe_mpc_freeze_j1_20261104'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 600, 600
PROTECT = ['src', 'docs', 'tests', 'init_pfcs18_params.m', 'results/mpc_confirm_c1_20261028',
           'results/plant_solver_h1_20261104', 'results/c1_solver_survey_i1_20261104']
REGS = ['mp5h_k4_s16', 'mpg_k3_s01']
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
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': '批准 J1',
                                       'criterion_2_handling': 'mp5h_k3_s16 recorded as a solver numerical case; '
                                       'replaced by H1 mp5h_ode15s_1ms (SUCCESS; ode45 identical)',
                                       'protocol': 'docs/MHE_MPC_FREEZE_J1_PROTOCOL.md', 'regressions': REGS,
                                       'src_changed': [], 'matlab_wall_limit_seconds': CAP, 'conclusion_allowed': False})
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files(PROTECT), f, indent=0)
    print('PROTECT done', flush=True)


def stage(name, expr, limit):
    limit = min(limit, CAP - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    d = OUT / name
    d.mkdir()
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
    e.append({'name': name, 'seconds': elapsed}); write(p, e)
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
        d, rec = stage('extract', f"addpath('{q(TEST)}');j1_extract('{q(C1)}','{q(OUT / 'extract')}');", 120)
        cfg = read(d / 'frozen_config.json') if (d / 'frozen_config.json').exists() else {}
        steps.append({'step': 'extract', 'passed': cfg.get('consistent') is True and cfg.get('declarations') == 140,
                      **rec})
        if not steps[-1]['passed']:
            stop = 'EXTRACT_FAILED'
    for name in REGS:
        if stop:
            steps.append({'step': f'reg_{name}', 'status': 'NOT_STARTED', 'reason': stop}); continue
        d, rec = stage(f'reg_{name}', f"addpath('{q(TEST)}');j1_case('{q(ROOT)}','{q(C1)}','{q(OUT / ('reg_' + name))}',"
                                      f"'{name}');", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': f'reg_{name}', 'passed': ok, 'comparison': s.get('comparison'), **rec})
        if not ok:
            stop = f'REG_{name.upper()}_FAILED'
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def criteria():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    run = read(OUT / 'run_summary.json')
    c1_record = cm.record

    def record(arm, lv, n):
        d, alias = c1_record(arm, lv, n)
        return (H1 / 'mp5h_ode15s_1ms', alias) if d.name == 'mp5h_k3_s16' else (d, alias)

    cm.record = record
    new = {(a, lv, n): cm.case(a, lv, n) for a in cm.ARMS for lv in cm.LEVELS for n in range(1, 17)}
    rows = [r for r in new.values() if r is not None]
    runs = [r for r in rows if not r['rule_alias']]
    full = lambda a, lv, n: new[(a, lv, n)]['full_rmse_m']
    rel = lambda a, b, lv: 100 * cm.mean([full(a, lv, n) / full(b, lv, n) - 1 for n in range(1, 17)])
    reg = read(C1 / 'regression_summary.json')
    c = {'rows': len(rows), 'complete': len(rows) == 320, 'runs': len(runs),
         'runs_safe': sum(1 for r in runs if cm.safe(r)),
         'runs_unsafe': [f"{r['arm']}|{r['level']}|{r['scene']}" for r in runs if not cm.safe(r)],
         'replaced': {'mp5h_k3_s16': str((H1 / 'mp5h_ode15s_1ms').relative_to(ROOT))},
         'c1_regression_passed': reg.get('passed') is True, 'j1_steps_passed': run['stop_reason'] == ''}
    for name, a, b in (('mpg_vs_mp5h_pct', 'MPG', 'MP5H'), ('mpg_vs_fg_pct', 'MPG', 'FG'), ('mp5h_vs_f_pct', 'MP5H', 'F'),
                       ('fg_vs_f_pct', 'FG', 'F')):
        c[name] = {lv: rel(a, b, lv) for lv in cm.LEVELS}
    c['gate_regression'] = c['c1_regression_passed'] and c['j1_steps_passed']
    c['gate_safe'] = c['runs'] == 280 and c['runs_safe'] == 280
    c['gate_no_level_worse'] = c['complete'] and all(v <= 0 for v in c['mpg_vs_mp5h_pct'].values())
    c['freeze'] = bool(c['gate_regression'] and c['gate_safe'] and c['gate_no_level_worse'])
    c['conclusion_allowed'] = False
    write(OUT / 'criteria.json', c)
    print(json.dumps({k: c[k] for k in ('runs', 'runs_safe', 'runs_unsafe', 'gate_regression', 'gate_safe',
                                         'gate_no_level_worse', 'freeze')}, indent=1))
    for k in ('mpg_vs_mp5h_pct', 'mpg_vs_fg_pct', 'mp5h_vs_f_pct', 'fg_vs_f_pct'):
        print(k, {lv: round(v, 2) for lv, v in c[k].items()})


def hashes():
    h = files(['src', 'init_pfcs18_params.m'])
    write(OUT / 'src_hashes.json', h)
    agg = hashlib.sha256(''.join(f'{k}\n{v}\n' for k, v in sorted(h.items())).encode()).hexdigest()
    write(OUT / 'src_hashes_aggregate.json', {'files': len(h), 'aggregate_sha256': agg})
    print(f'HASHES files={len(h)} aggregate={agg}', flush=True)


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'expected_changed': [],
                                         'passed': changed == [], 'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'criteria': criteria, 'hashes': hashes, 'close': close}[sys.argv[1]]()

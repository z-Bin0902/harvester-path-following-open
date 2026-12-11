"""Approved F1 package (docs/MHE_MPC_FIX_F1_PROTOCOL.md): fit-RMS limit for the MHE full actuator fit.

Modes: protect (hash snapshot, before the src edit), scan (JVM check and the read-only affected-run scan, before
the src edit), run (2 regressions, then every affected rerun), criteria (C1 freeze gate with the reruns swapped
in), close (protected check). One MATLAB ledger capped at 3600 s, each simulation at 600 s, no retries.
"""
from pathlib import Path
import hashlib, importlib.util, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
OUT = ROOT / 'results/mhe_mpc_fix_f1_20261104'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT, LIMIT_DEG, MAX_AFFECTED = 3600, 600, 0.5, 15
PROTECT = ['src', 'docs', 'tests', 'results/mpc_confirm_c1_20261028', 'results/mhe_mpc_fix_e1_20261104',
           'results/mhe_mpc_diag_e2_20261104']
EXPECTED_CHANGED = ['src/fixed_mpc_scenario_runner.m', 'src/mhe_actuator_identify.m']
APPROVAL = '批准 F1'
PACKAGE = ('全参数辨识结果拟合误差超过 0.5° 不用、沿用上一组参数；改 src/mhe_actuator_identify.m（默认关闭）与 '
           'src/fixed_mpc_scenario_runner.m（开关 actuator_identification_max_fit_rms_deg，只在 MHE-MPC 打开辨识时接受）；'
           '待冻结配置 = C1 的 MP5H/MPG + 0.5° 上限 + E1 重解开关；先只读扫描 C1 全部 140 条 MHE 运行找受影响运行（>15 条即停）；'
           '回归 2 条须与 C1 逐点相同；重跑全部受影响运行（必含 mp5h_k3_s16）；按 C1 冻结判据评估（不放宽，重解拍算求解失败）；'
           '全过则写 docs/MHE_MPC_FREEZE.md；MATLAB ≤ 60 分钟、单条 600 s、不重跑；不动 Plant、F/FG、默认值、权重与其他辨识'
           '参数，不训练，不推进正式验证门。')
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


def sources():
    return {str(p.relative_to(ROOT)): digest(p) for p in sorted((ROOT / 'src').rglob('*'))
            if p.is_file() and p.name != '.DS_Store'}


def protect():
    OUT.mkdir()
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': APPROVAL, 'approved_package': PACKAGE,
                                       'protocol': 'docs/MHE_MPC_FIX_F1_PROTOCOL.md',
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'max_affected_reruns': MAX_AFFECTED, 'training': False,
                                       'src_changed': EXPECTED_CHANGED, 'conclusion_allowed': False})
    files = {}
    for top in PROTECT:
        for p in sorted((ROOT / top).rglob('*')):
            if p.is_file() and p.name != '.DS_Store' and not str(p).startswith(str(TEST)):
                files[str(p.relative_to(ROOT))] = digest(p)
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files, f, indent=0)
    print(f'PROTECT files={len(files)}', flush=True)


def stage(name, expr, limit):
    """One reserved, non-retriable MATLAB process; the directory must not exist yet."""
    limit = min(limit, CAP - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    assert (Path(JAVA) / 'bin/java').is_file() and (Path(JAVA) / 'release').is_file(), f'JRE missing at {JAVA}'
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


def scan():
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    jvm = rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')
    stop, s = '', {}
    if not jvm:
        stop = 'JVM_CHECK_FAILED'
    else:
        d, rec = stage('scan', f"addpath('{q(TEST)}');f1_scan('{q(C1)}','{q(OUT / 'scan')}',{LIMIT_DEG});", 600)
        s = read(d / 'scan.json') if (d / 'scan.json').exists() else {}
        if rec['status'] != 'RETURNED' or not s:
            stop = 'SCAN_FAILED'
        elif s['affected_count'] > MAX_AFFECTED:
            stop = 'TOO_MANY_AFFECTED'
        elif 'mp5h_k3_s16' not in s['affected']:
            stop = 'TARGET_NOT_AFFECTED'
    write(OUT / 'scan_summary.json', {'jvm_passed': jvm, 'stop_reason': stop, 'affected': s.get('affected'),
                                      'matlab_ledger_seconds': used(), 'src_before_edit': sources()})
    print(f"SCAN stop={stop!r} affected={s.get('affected')} ledger={used():.0f}s", flush=True)


def pick(affected, preferred, prefix):
    if preferred not in affected:
        return preferred
    names = sorted(p.name for p in (C1 / 'matrix').glob(prefix + '*') if p.name not in affected)
    return names[0]


def run():
    sc = read(OUT / 'scan_summary.json')
    assert sc['stop_reason'] == '', 'Scan did not pass.'
    affected = sc['affected']
    regs = [pick(affected, 'mp5h_k4_s16', 'mp5h_'), pick(affected, 'mpg_k3_s01', 'mpg_')]
    src = sources()
    write(OUT / 'sources_at_run.json', src)
    steps, stop = [], ''
    plan = [(f'reg_{n}', n, 'true') for n in regs] + [(f'rerun_{n}', n, 'false') for n in affected]
    for step, name, must in plan:
        if stop:
            steps.append({'step': step, 'status': 'NOT_STARTED', 'reason': stop}); continue
        if CAP - used() < CASE_LIMIT:
            stop = 'BUDGET'; steps.append({'step': step, 'status': 'NOT_STARTED', 'reason': stop}); continue
        d, rec = stage(step, f"addpath('{q(TEST)}');f1_case('{q(ROOT)}','{q(C1)}','{q(OUT / step)}','{name}',"
                             f"{LIMIT_DEG},{must});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': step, 'case': name, 'passed': ok, 'comparison': s.get('comparison'),
                      'retry_ticks': s.get('retry_ticks'), 'fallback_ticks': s.get('fallback_ticks'),
                      'fits_rejected_by_limit': s.get('fits_rejected_by_limit'), 'outcome': s.get('outcome'),
                      'peak_m': s.get('peak_m'), 'full_rmse_m': s.get('full_rmse_m'), **rec})
        if not ok:
            stop = f'{step.upper()}_FAILED'
    unchanged = sources() == src
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'regressions': regs, 'reruns': affected,
                                     'src_unchanged_during_run': unchanged, 'matlab_ledger_seconds': used(),
                                     'cap_seconds': CAP})
    print(f'RUN stop={stop!r} src_unchanged={unchanged} ledger={used():.0f}s', flush=True)


def criteria():
    spec = importlib.util.spec_from_file_location('c1_metrics', ROOT / 'tests/mpc_confirm_c1/c1_metrics.py')
    argv, sys.argv = sys.argv, [sys.argv[0], str(ROOT)]
    cm = importlib.util.module_from_spec(spec); spec.loader.exec_module(cm)
    sys.argv = argv
    run = read(OUT / 'run_summary.json')
    swap = {n: OUT / f'rerun_{n}' for n in run['reruns']}
    c1_record = cm.record
    old = {(a, lv, n): cm.case(a, lv, n) for a in cm.ARMS for lv in cm.LEVELS for n in range(1, 17)}

    def record(arm, lv, n):
        d, alias = c1_record(arm, lv, n)
        return (swap[d.name], alias) if d.name in swap else (d, alias)

    cm.record = record
    new = {(a, lv, n): cm.case(a, lv, n) for a in cm.ARMS for lv in cm.LEVELS for n in range(1, 17)}
    rows = [r for r in new.values() if r is not None]
    runs = [r for r in rows if not r['rule_alias']]
    full = lambda k, a, lv, n: k[(a, lv, n)]['full_rmse_m']
    rel = lambda k, a, b, lv: 100 * cm.mean([full(k, a, lv, n) / full(k, b, lv, n) - 1 for n in range(1, 17)])
    reg = read(C1 / 'regression_summary.json')
    steps = {s['step']: s for s in run['steps']}
    c = {'rows': len(rows), 'complete': len(rows) == 320, 'runs': len(runs),
         'runs_safe': sum(1 for r in runs if cm.safe(r)),
         'runs_unsafe': [f"{r['arm']}|{r['level']}|{r['scene']}" for r in runs if not cm.safe(r)],
         'swapped': sorted(swap), 'all_steps_ran': run['stop_reason'] == '',
         'c1_regression_passed': reg.get('passed') is True,
         'f1_regressions_passed': all(steps.get(f'reg_{n}', {}).get('passed') is True for n in run['regressions'])}
    for name, a, b in (('mpg_vs_mp5h_pct', 'MPG', 'MP5H'), ('mpg_vs_fg_pct', 'MPG', 'FG'), ('mp5h_vs_f_pct', 'MP5H', 'F')):
        c[name] = {lv: rel(new, a, b, lv) for lv in cm.LEVELS}
        c[name + '_c1'] = {lv: rel(old, a, b, lv) for lv in cm.LEVELS}
    keys = ('full_rmse_m', 'initial_rms_m', 'straight_rms_m', 'bend_rms_m', 'peak_m', 'fallback_count', 'outcome')
    c['swapped_comparison'] = {}
    for (a, lv, n), r in new.items():
        if r and r['record'].startswith('rerun_') and not r['rule_alias']:
            c['swapped_comparison'][f'{a}|{lv}|{n}'] = {'f1': {k: r.get(k) for k in keys},
                                                         'c1': {k: old[(a, lv, n)].get(k) for k in keys},
                                                         'fixed_F': {k: old[('F', lv, n)].get(k) for k in keys}}
    c['gate_regression'] = c['c1_regression_passed'] and c['f1_regressions_passed'] and c['all_steps_ran']
    c['gate_safe'] = c['runs'] == 280 and c['runs_safe'] == 280
    c['gate_no_level_worse'] = c['complete'] and all(v <= 0 for v in c['mpg_vs_mp5h_pct'].values())
    c['freeze'] = bool(c['gate_regression'] and c['gate_safe'] and c['gate_no_level_worse'])
    c['conclusion_allowed'] = False
    write(OUT / 'criteria.json', c)
    print(json.dumps({k: c[k] for k in ('runs', 'runs_safe', 'runs_unsafe', 'swapped', 'gate_regression', 'gate_safe',
                                         'gate_no_level_worse', 'freeze')}, ensure_ascii=False, indent=1))
    for k in ('mpg_vs_mp5h_pct', 'mpg_vs_fg_pct', 'mp5h_vs_f_pct'):
        print(k, {lv: round(v, 2) for lv, v in c[k].items()}, 'C1', {lv: round(v, 2) for lv, v in c[k + '_c1'].items()})
    print(json.dumps(c['swapped_comparison'], ensure_ascii=False, indent=1))


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'expected_changed': EXPECTED_CHANGED,
                                         'passed': changed == EXPECTED_CHANGED, 'matlab_ledger_seconds': used()})
    write(OUT / 'src_hashes_at_close.json', sources())
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'scan': scan, 'run': run, 'criteria': criteria, 'close': close}[sys.argv[1]]()

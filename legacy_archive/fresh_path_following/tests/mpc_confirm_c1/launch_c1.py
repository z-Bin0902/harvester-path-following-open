"""Approved C1 package (docs/MPC_CONFIRM_C1_PROTOCOL.md).

Modes: protect (hash snapshot), check (pcode compile), preflight (zero-Plant scene check), regression (2 runs
once), matrix (280 runs once), plots, close. No src edit is allowed: close expects zero changed protected files.
Every MATLAB process is wall-clock limited and recorded in one ledger capped at 7 h; no new simulation starts
when less than 600 s remain. Run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/mpc_confirm_c1_20261028'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
# Persistent JRE (amendment 01): the earlier copy under /private/tmp was purged by macOS on 2026-10-28.
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
GLOBAL, RESERVE, CASE_LIMIT = 25200, 600, 600
EXTENDED = 30600   # amendment 02: 7 h + 1.5 h, only for matrix cases the 7 h launcher had not started
CAP = GLOBAL
LIMITS = {'check': 300, 'preflight': 300, 'plots': 300, 'jvm_check': 120}
FAST = [n for n in range(1, 17) if n % 4 == 0]   # 2.0 m/s scenes: stiffening off by rule
REGRESSION = [('REGFG', 'K2', 5), ('REGMPG', 'K1', 4)]
MATRIX = [(arm, k, n) for k in ('K0', 'K1', 'K2', 'K3', 'K4') for n in range(1, 17)
          for arm in (('MP5H', 'F') if n in FAST else ('MP5H', 'MPG', 'F', 'FG'))]
FIRST4 = {f'{a.lower()}_{k.lower()}_s{n:02d}' for a, k, n in MATRIX[:4]}
PROTECT = ['src', 'docs', 'tests', 'results/mhe_actuator_stage5h_20261026', 'results/mhe_actuator_stage4_20261025',
           'results/mpc_weight_schedule_s1_20261027', 'results/mpc_firm_m1_20261027',
           'results/mhe_actuator_stage2_20261024/peff_attempt_01', 'results/frozen_fusion_mhe_evidence_20261021',
           'results/unified_four_algorithm_20261023']
APPROVAL = ('批准 C1：16 个新场景（4 条路径，含双 Ω × 4 档速度），F/FG/MP5H/MPG × K0–K4 共 280 条，加 2 条回归；'
            '判据通过则冻结 MHE-MPC；MATLAB ≤ 7 小时、单条 600 秒、不重跑、不训练、Plant 不动、不改 src，完成后给我结论和最终图。')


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


def sources():
    files = [ROOT / 'docs/MPC_CONFIRM_C1_PROTOCOL.md'] + sorted(TEST.glob('*.m'))
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def ledger():
    p = OUT / 'matlab_ledger.json'
    return read(p) if p.exists() else []


def ledger_add(mode, name, seconds):
    e = ledger(); e.append({'mode': mode, 'name': name, 'seconds': seconds, 'finished_unix': time.time()})
    write(OUT / 'matlab_ledger.json', e)


def used():
    return sum(e['seconds'] for e in ledger())


def ensure_out():
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {
            'user_approved': True, 'approval_text': APPROVAL, 'protocol': 'docs/MPC_CONFIRM_C1_PROTOCOL.md',
            'matlab_total_wall_limit_seconds': GLOBAL, 'simulation_reserve_seconds': RESERVE,
            'case_limit_seconds': CASE_LIMIT, 'regression': REGRESSION, 'matrix_cases': len(MATRIX),
            'automatic_retry': False, 'training': False, 'plant_changed': False, 'src_changed': False,
            'conclusion_allowed': False})


def run_process(expr, directory, limit):
    directory.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    assert (Path(JAVA) / 'bin/java').is_file() and (Path(JAVA) / 'release').is_file(), f'JRE missing at {JAVA}'
    env['MATLAB_JAVA'] = JAVA
    began = time.time()
    result = {'started_unix': began, 'wall_limit_seconds': limit, 'status': 'RESERVED_NO_RETRY'}
    write(directory / 'attempt.json', result)
    timed_out = False
    with (directory / 'console.log').open('wb') as log:
        proc = subprocess.Popen([MATLAB, '-batch', expr], stdout=log, stderr=subprocess.STDOUT,
                                env=env, cwd=str(directory), start_new_session=True)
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
    result.update(exit_code=proc.returncode, timed_out=timed_out, elapsed_seconds=time.time() - began,
                  status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
    write(directory / 'attempt.json', result)
    return result


def expression(call, out):
    q = lambda p: str(p).replace("'", "''")
    return (f"root='{q(ROOT)}';out='{q(out)}';res='{q(OUT)}';"
            f"addpath(fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','unified_four_algorithm_20261023'));{call}")


def single(mode, call):
    ensure_out()
    limit = min(LIMITS[mode], CAP - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith(mode + '_attempt_'))
    d = OUT / f'{mode}_attempt_{n:02d}'
    d.mkdir()
    write(d / 'sources.json', sources())
    r = run_process(expression(call, d), d, limit)
    ledger_add(mode, d.name, r['elapsed_seconds'])
    print(f"END {d.name}: {r['status']} {r['elapsed_seconds']:.0f}s ledger {used():.0f}s", flush=True)
    return d


def jvm_check():
    """Start MATLAB once with MATLAB_JAVA and require the expected Java version before any case is reserved."""
    # -batch loads Java lazily, so call it: the SHA-256 path is what pfcs_controller_config_fingerprint uses.
    d = single('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                            "h=typecast(md.digest(int8('abc')),'uint8');"
                            "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                            "lower(reshape(dec2hex(h,2)',1,[])));")
    log = (d / 'console.log').read_text(errors='replace')
    ok = read(d / 'attempt.json')['status'] == 'RETURNED' and \
        'JVM 17.0.20.1+1 SHA ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad' in log
    write(d / 'jvm_check.json', {'passed': ok, 'java_home': JAVA})
    assert ok, f'JVM check failed, see {d}/console.log'


def simulate(stage, cases, stop_on_failure, records=None, full_limit=False):
    if records is None:
        write(OUT / f'{stage}_sources.json', sources())
    records, stop = list(records or []), ''
    for arm, k, n in cases:
        name = f'{arm.lower()}_{k.lower()}_s{n:02d}'
        remaining = CAP - used() - RESERVE
        if stop or remaining < (CASE_LIMIT if full_limit else 60):
            stop = stop or 'BUDGET_RESERVE_REACHED'
            records.append({'case': name, 'status': 'NOT_STARTED', 'reason': stop})
            continue
        d = OUT / stage / name
        r = run_process(expression(f"c1_case(root,res,out,'{arm}','{k}',{n});", d), d, min(CASE_LIMIT, remaining))
        ledger_add(stage, name, r['elapsed_seconds'])
        rec = dict(case=name, arm=arm, mismatch=k, scene=n, **r)
        if (d / 'summary.json').exists():
            s = read(d / 'summary.json')
            rec.update(execution_status=s.get('execution_status'), passed=s.get('passed'), outcome=s.get('outcome'),
                       full_rmse_m=s.get('full_rmse_m'), fallback_count=s.get('fallback_count'))
        records.append(rec)
        write(OUT / f'{stage}_attempts.json', records)
        print(f"{name}: {r['status']} {r['elapsed_seconds']:.0f}s passed={rec.get('passed')} rmse={rec.get('full_rmse_m')} "
              f"fallback={rec.get('fallback_count')}", flush=True)
        if stop_on_failure(rec):
            stop = f'STOP_AFTER_{name}'
    assert read(OUT / f'{stage}_sources.json') == sources(), 'Sources changed during the run.'
    return records, stop


def adopt(d, limit):
    """Amendment 02: wait for the in-flight case whose launcher was stopped, under the same wall limit."""
    a = read(d / 'attempt.json'); began = a['started_unix']
    tag = f"out='{d}'"
    ps = subprocess.run(['ps', '-Ao', 'pgid=,args='], capture_output=True, text=True, errors='replace').stdout
    groups = {int(l.split()[0]) for l in ps.splitlines() if tag in l}
    assert groups or (d / 'summary.json').exists(), f'No MATLAB process or summary for {d.name}.'

    def alive():
        for g in groups:
            try:
                os.killpg(g, 0); return True
            except ProcessLookupError:
                pass
        return False

    timed_out = False
    while alive():
        if time.time() - began >= limit - 3:
            timed_out = True
            for g in groups:
                try:
                    os.killpg(g, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            time.sleep(5)
            for g in groups:
                try:
                    os.killpg(g, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            break
        time.sleep(0.2)
    a.update(exit_code=None, timed_out=timed_out, elapsed_seconds=time.time() - began, adopted_after_launcher_stop=True,
             status='TIMEOUT' if timed_out else ('RETURNED' if (d / 'summary.json').exists() else 'PROCESS_FAILURE'))
    write(d / 'attempt.json', a)
    return a


def protect():
    ensure_out()
    files = {}
    for top in PROTECT:
        for p in sorted((ROOT / top).rglob('*')):
            if p.is_file() and p.name != '.DS_Store' and not str(p).startswith(str(TEST)):
                files[str(p.relative_to(ROOT))] = digest(p)
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files, f, indent=0)
    print(f'PROTECT files={len(files)}', flush=True)


def protected_check():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'matlab_ledger_seconds': used(),
                                         'expected_changed': []})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if (OUT / 'authorization_amendment_02.json').exists():
        CAP = EXTENDED
    if mode == 'protect':
        protect()
    elif mode == 'check':
        single('check', "fs=dir(fullfile(root,'tests','mpc_confirm_c1','*.m'));"
                        "for k=1:numel(fs),pcode(fullfile(fs(k).folder,fs(k).name));end;"
                        "delete(fullfile(out,'*.p'));"
                        "fid=fopen(fullfile(out,'compiled_clean.txt'),'w');fprintf(fid,'%d',numel(fs));fclose(fid);"
                        "fprintf('CHECK %d\\n',numel(fs));")
    elif mode == 'preflight':
        single('preflight', 'c1_preflight(root,out);')
    elif mode == 'regression':
        d = sorted(OUT.glob('check_attempt_*'))[-1]
        assert (d / 'compiled_clean.txt').exists() and read(d / 'sources.json') == sources(), 'check not passed.'
        d = sorted(OUT.glob('preflight_attempt_*'))[-1]
        assert read(d / 'preflight.json')['passed'] is True and read(d / 'sources.json') == sources(), 'preflight not passed.'
        jvm_check()
        with (OUT / 'regression_reserved.json').open('x') as f:
            json.dump({'reserved_unix': time.time()}, f)
        records, stop = simulate('regression', REGRESSION, lambda r: r.get('passed') is not True)
        passed = not stop and all(r.get('passed') is True for r in records)
        write(OUT / 'regression_summary.json', {'records': records, 'stop': stop, 'passed': passed})
        print(f'REGRESSION passed={passed}', flush=True)
    elif mode == 'matrix':
        assert read(OUT / 'regression_summary.json')['passed'] is True, 'Regression not passed.'
        assert read(OUT / 'regression_sources.json') == sources(), 'Sources changed since the regression.'
        jvm_check()
        with (OUT / 'matrix_reserved.json').open('x') as f:
            json.dump({'reserved_unix': time.time(), 'cases': len(MATRIX), 'automatic_retry': False}, f)
        records, stop = simulate('matrix', MATRIX, lambda r: r['case'] in FIRST4 and r.get('passed') is not True)
        done = [r for r in records if r.get('status') != 'NOT_STARTED']
        write(OUT / 'matrix_summary.json', {'records': records, 'stop': stop, 'attempted': len(done),
                                            'passed': sum(1 for r in done if r.get('passed') is True),
                                            'matlab_ledger_seconds': used()})
        print(f'MATRIX attempted={len(done)} stop={stop or "none"} ledger={used():.0f}s', flush=True)
    elif mode == 'continue':
        # Amendment 02: the 7 h matrix launcher was stopped mid-case. Finish that case, then run the cases not yet
        # started, once, in the original order under the 8.5 h cap, each with the full 600 s limit.
        assert CAP == EXTENDED and not (OUT / 'matrix_summary.json').exists(), 'Continue mode not applicable.'
        assert read(OUT / 'matrix_sources.json') == sources(), 'Sources changed since the matrix started.'
        with (OUT / 'matrix_continue_reserved.json').open('x') as f:
            json.dump({'reserved_unix': time.time(), 'cap_seconds': CAP, 'automatic_retry': False}, f)
        records = read(OUT / 'matrix_attempts.json'); seen = {r['case'] for r in records}
        names = {f'{a.lower()}_{k.lower()}_s{n:02d}': (a, k, n) for a, k, n in MATRIX}
        inflight = [m for m in names if m not in seen and (OUT / 'matrix' / m).exists()]
        assert len(inflight) <= 1, inflight
        for m in inflight:
            d = OUT / 'matrix' / m; r = adopt(d, CASE_LIMIT); ledger_add('matrix', m, r['elapsed_seconds'])
            a, k, n = names[m]; rec = dict(case=m, arm=a, mismatch=k, scene=n, **r)
            if (d / 'summary.json').exists():
                s = read(d / 'summary.json')
                rec.update(execution_status=s.get('execution_status'), passed=s.get('passed'), outcome=s.get('outcome'),
                           full_rmse_m=s.get('full_rmse_m'), fallback_count=s.get('fallback_count'))
            records.append(rec); seen.add(m); write(OUT / 'matrix_attempts.json', records)
            print(f"{m}: {r['status']} {r['elapsed_seconds']:.0f}s passed={rec.get('passed')} "
                  f"rmse={rec.get('full_rmse_m')} fallback={rec.get('fallback_count')} (adopted)", flush=True)
        jvm_check()
        records, stop = simulate('matrix', [c for m, c in names.items() if m not in seen], lambda r: False,
                                 records=records, full_limit=True)
        done = [r for r in records if r.get('status') != 'NOT_STARTED']
        write(OUT / 'matrix_summary.json', {'records': records, 'stop': stop, 'attempted': len(done),
                                            'passed': sum(1 for r in done if r.get('passed') is True),
                                            'matlab_ledger_seconds': used(), 'amendment_02_continue': True})
        print(f'MATRIX attempted={len(done)} stop={stop or "none"} ledger={used():.0f}s', flush=True)
    elif mode == 'plots':
        single('plots', 'c1_plots(root,res,out);')
    elif mode == 'close':
        protected_check()

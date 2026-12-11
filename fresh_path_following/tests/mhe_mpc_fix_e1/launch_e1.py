"""Approved E1 package (docs/MHE_MPC_FIX_E1_PROTOCOL.md): rate-slack retry for MHE-MPC after a failed hard QP.

Modes: protect (hash snapshot, before the src edit), pre (JVM check, offline gate and C1 premise, before the src
edit), run (reg_off, reg_on, target, analysis in that order with the protocol stop rules), close (protected
check). One MATLAB ledger capped at 1800 s, each simulation at 600 s, no retries. Run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
D2 = ROOT / 'results/mpc_qp_snapshot_d2_20261029'
OUT = ROOT / 'results/mhe_mpc_fix_e1_20261104'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 1800, 600
PROTECT = ['src', 'docs', 'tests', 'results/mpc_confirm_c1_20261028', 'results/mpc_qp_fallback_d1_20261029',
           'results/mpc_qp_snapshot_d2_20261029']
EXPECTED_CHANGED = ['src/anmpc_qp.m', 'src/fixed_mpc_scenario_runner.m']
APPROVAL = '批准 E1'
PACKAGE = ('硬约束二次规划失败（不可行或迭代上限）时打开现有转速松弛重解一次，正常求解不变；改 src/anmpc_qp.m（默认关闭）'
           '与 src/fixed_mpc_scenario_runner.m（shadow 选项 mpc_rate_soft_retry，只在 MHE-MPC 下接受）；离线用 D2 的 4 个失败'
           '快照验证，读 C1 确认其余 139 条 MHE 运行每拍正常求解；回归 mpg_k3_s01（开关关）与 mp5h_k4_s16（开关开）须与 C1 '
           '逐点相同；开关开重跑 mp5h_k3_s16（同时开快照）；MATLAB ≤ 30 分钟、单条 600 s、不重跑；沿用 C1 冻结判据不放宽，'
           '重解成功的拍不算 fallback、单独计数；判据全过则写 docs/MHE_MPC_FREEZE.md（不改 src 默认值）；不动 Plant、参数、'
           '权重、默认值、F/FG，不训练，不推进正式验证门；峰值只报告。')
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
                                       'protocol': 'docs/MHE_MPC_FIX_E1_PROTOCOL.md',
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'simulations': ['reg_off', 'reg_on', 'target'], 'training': False,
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


def pre():
    steps, stop = [], ''
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    ok = rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')
    steps.append({'step': 'jvm_check', 'passed': ok, **rec})
    if not ok:
        stop = 'JVM_CHECK_FAILED'
    if stop:
        steps.append({'step': 'precheck', 'status': 'NOT_STARTED', 'reason': stop})
    else:
        d, rec = stage('precheck', f"addpath('{q(TEST)}');e1_precheck('{q(ROOT)}','{q(C1)}','{q(D2)}','{q(OUT / 'precheck')}');",
                       600)
        s = read(d / 'precheck.json') if (d / 'precheck.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': 'precheck', 'passed': ok, 'offline_passed': (s.get('offline') or {}).get('passed'),
                      'c1_premise_passed': (s.get('c1_other_runs') or {}).get('passed'), **rec})
        if not ok:
            stop = 'PRECHECK_FAILED'
    write(OUT / 'pre_summary.json', {'steps': steps, 'stop_reason': stop, 'matlab_ledger_seconds': used(),
                                     'src_before_edit': sources()})
    print(f'PRE stop={stop!r} ledger={used():.0f}s', flush=True)


def run():
    assert read(OUT / 'pre_summary.json')['stop_reason'] == '', 'Precheck did not pass.'
    src = sources()
    write(OUT / 'sources_at_run.json', src)
    steps, stop = [], ''
    plan = (('reg_off', 'mpg_k3_s01', 'false', 'false', 'true'),
            ('reg_on', 'mp5h_k4_s16', 'true', 'false', 'true'),
            ('target', 'mp5h_k3_s16', 'true', 'true', 'false'))
    for step, name, retry, capture, must in plan:
        if stop:
            steps.append({'step': step, 'status': 'NOT_STARTED', 'reason': stop}); continue
        d, rec = stage(step, f"addpath('{q(TEST)}');e1_case('{q(ROOT)}','{q(C1)}','{q(OUT / step)}','{name}',"
                             f"{retry},{capture},{must});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': step, 'case': name, 'passed': ok, 'comparison': s.get('comparison'),
                      'retry_ticks': s.get('retry_ticks'), 'fallback_ticks': s.get('fallback_ticks'),
                      'outcome': s.get('outcome'), 'peak_m': s.get('peak_m'), 'full_rmse_m': s.get('full_rmse_m'),
                      **rec})
        if not ok:
            stop = f'{step.upper()}_FAILED'
    if stop:
        steps.append({'step': 'analysis', 'status': 'NOT_STARTED', 'reason': stop})
    else:
        d, rec = stage('analysis', f"addpath('{q(TEST)}');e1_analyze('{q(ROOT)}','{q(C1)}','{q(OUT)}');", 600)
        steps.append({'step': 'analysis', 'passed': rec['status'] == 'RETURNED', **rec})
    unchanged = sources() == src
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': unchanged,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    print(f'RUN stop={stop!r} src_unchanged={unchanged} ledger={used():.0f}s', flush=True)


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'expected_changed': EXPECTED_CHANGED,
                                         'passed': changed == EXPECTED_CHANGED, 'matlab_ledger_seconds': used()})
    write(OUT / 'src_hashes_at_close.json', sources())
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'pre': pre, 'run': run, 'close': close}[sys.argv[1]]()

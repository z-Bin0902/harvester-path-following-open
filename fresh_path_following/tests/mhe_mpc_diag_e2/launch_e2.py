"""Approved E2 package (docs/MHE_MPC_DIAG_E2_PROTOCOL.md): diagnosis of the K3 reversal overshoot of MHE-MPC.

Modes: protect (hash snapshot, before the src edit), part1 (JVM check and read-only analysis, before the src
edit), run (reg, hold_wn, hold_all, figure, with the protocol stop rules), verdict (pre-declared reading),
close (protected check). One MATLAB ledger capped at 1200 s, each simulation at 600 s, no retries.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
D2 = ROOT / 'results/mpc_qp_snapshot_d2_20261029'
E1 = ROOT / 'results/mhe_mpc_fix_e1_20261104'
OUT = ROOT / 'results/mhe_mpc_diag_e2_20261104'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 1200, 600
T0, T1 = 46.0, 62.0
PROTECT = ['src', 'docs', 'tests', 'results/mpc_confirm_c1_20261028', 'results/mpc_qp_snapshot_d2_20261029',
           'results/mhe_mpc_fix_e1_20261104']
EXPECTED_CHANGED = ['src/anmpc_sfun.m', 'src/fixed_mpc_scenario_runner.m']
APPROVAL = '批准 E2'
PACKAGE = ('第一部分只读：读 C1 的 mp5h_k2/k3/k4_s16、f_k3_s16、D2 快照与 E1 目标运行，分析辨识参数与更新窗口内的速率饱和、'
           'MPC 13 步预测与真值、MHE 状态估计与真值、MHE-MPC 与固定 MPC 的指令。第二部分：src 加默认关闭的诊断开关 '
           'mpc_actuator_hold（anmpc_sfun.m、fixed_mpc_scenario_runner.m，只在 MHE-MPC 下接受），以 E1 目标运行为基准跑 '
           '回归、46–62 s 只固定 wn、同段固定 wn/zeta/offset 三条；判读按 36 cm 峰值差距 ⅔/⅓；MATLAB ≤ 20 分钟、单条 600 s、'
           '不重跑；不修正、不冻结、不改辨识算法/参数/权重/默认值，不动 Plant、F/FG，不训练。')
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
                                       'protocol': 'docs/MHE_MPC_DIAG_E2_PROTOCOL.md',
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'simulations': ['reg', 'hold_wn', 'hold_all'], 'training': False,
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
    """One reserved MATLAB process; the directory must not exist yet."""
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


def part1(attempt='part1'):
    if not (OUT / 'jvm_check').exists():
        d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                    "h=typecast(md.digest(int8('abc')),'uint8');"
                                    "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                    "lower(reshape(dec2hex(h,2)',1,[])));", 120)
        ok = rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')
        write(OUT / 'jvm_check/passed.json', {'passed': ok})
        if not ok:
            print('STOP JVM_CHECK_FAILED', flush=True); return
    d, rec = stage(attempt, f"addpath('{q(TEST)}');e2_readonly('{q(ROOT)}','{q(C1)}','{q(D2)}','{q(E1)}','{q(OUT / attempt)}');",
                   600)
    ok = rec['status'] == 'RETURNED' and (d / 'part1.json').exists()
    write(OUT / f'{attempt}_summary.json', {'passed': ok, **rec, 'src_before_edit': sources()})
    print(f'PART1 {attempt} passed={ok}', flush=True)


def run():
    src = sources()
    write(OUT / 'sources_at_run.json', src)
    steps, stop = [], ''
    for step, fields in (('reg', ''), ('hold_wn', 'wn'), ('hold_all', 'all')):
        if stop:
            steps.append({'step': step, 'status': 'NOT_STARTED', 'reason': stop}); continue
        d, rec = stage(step, f"addpath('{q(TEST)}');e2_case('{q(ROOT)}','{q(C1)}','{q(E1 / 'target')}','{q(OUT / step)}',"
                             f"\"{fields}\",{T0},{T1});", CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': step, 'passed': ok, 'comparison': s.get('comparison'), 'retry_ticks': s.get('retry_ticks'),
                      'fallback_ticks': s.get('fallback_ticks'), 'outcome': s.get('outcome'), 'peak_m': s.get('peak_m'),
                      'full_rmse_m': s.get('full_rmse_m'), **rec})
        if not ok and step == 'reg':
            stop = 'REG_NOT_IDENTICAL'
    if not stop:
        d, rec = stage('figure', f"addpath('{q(TEST)}');e2_compare('{q(ROOT)}','{q(C1)}','{q(E1)}','{q(OUT)}');", 300)
        steps.append({'step': 'figure', 'passed': rec['status'] == 'RETURNED', **rec})
    unchanged = sources() == src
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': unchanged,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    print(f'RUN stop={stop!r} src_unchanged={unchanged} ledger={used():.0f}s', flush=True)


def verdict():
    base = read(E1 / 'target/summary.json')
    fixed = read(C1 / 'matrix/f_k3_s16/summary.json')
    gap = base['peak_m'] - fixed['peak_m']
    v = {'base_peak_cm': 100 * base['peak_m'], 'fixed_peak_cm': 100 * fixed['peak_m'], 'gap_cm': 100 * gap,
         'conclusion_allowed': False}
    keys = ('peak_m', 'full_rmse_m', 'first10_rmse_m', 'after15_rmse_m', 'fallback_count', 'outcome')
    v['runs'] = {'base': {k: base.get(k) for k in keys}, 'fixed': {k: fixed.get(k) for k in keys}}
    for step in ('hold_wn', 'hold_all'):
        p = OUT / step / 'summary.json'
        if not p.exists():
            continue
        s = read(p)
        r = (base['peak_m'] - s['peak_m']) / gap
        v['runs'][step] = {k: s.get(k) for k in keys}
        v['runs'][step].update(retry_ticks=s.get('retry_ticks'), fallback_ticks=s.get('fallback_ticks'),
                               first_difference_t_s=(s.get('comparison') or {}).get('first_controller_difference_t_s'))
        v[f'{step}_closed_fraction'] = r
        v[f'{step}_reading'] = '主因' if r >= 2 / 3 else ('不是主因' if r <= 1 / 3 else '部分原因')
    write(OUT / 'verdict.json', v)
    print(json.dumps(v, ensure_ascii=False, indent=1))


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'expected_changed': EXPECTED_CHANGED,
                                         'passed': changed == EXPECTED_CHANGED, 'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'part1': lambda: part1(*sys.argv[2:3]), 'run': run, 'verdict': verdict,
     'close': close}[sys.argv[1]]()

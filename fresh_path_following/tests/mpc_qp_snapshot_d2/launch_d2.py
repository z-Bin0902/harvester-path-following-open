"""Approved D2 package (docs/MPC_QP_SNAPSHOT_D2_PROTOCOL.md): QP snapshots of the C1 failure mp5h_k3_s16.

Modes: protect (hash snapshot, run before the src edit), run (JVM check, switch-off run, switch-on run, offline
analysis, in that order with the protocol stop rules), close (protected check). One MATLAB ledger capped at
1200 s, each simulation at 600 s, no retries. Run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
OUT = ROOT / 'results/mpc_qp_snapshot_d2_20261029'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 1200, 600
PROTECT = ['src', 'docs', 'tests', 'results/mpc_confirm_c1_20261028', 'results/mpc_qp_fallback_d1_20261029']
EXPECTED_CHANGED = ['src/fixed_mpc_scenario_runner.m']
APPROVAL = '批准 D2'
PACKAGE = ('在 src/fixed_mpc_scenario_runner.m 加一个默认关闭的二次规划快照开关（只记录、不改控制）；重新仿真 mp5h_k3_s16 两次'
           '（开关关、开关开），都须与 C1 记录逐点相同；离线找出卡住的约束及其与 wn 下调的关系；MATLAB ≤ 20 分钟、单条 600 秒；'
           '不改算法和参数、不修复、不训练、不冻结；完成后给我结论和图。')
JVM_OK = 'JVM 17.0.20.1+1 SHA ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad'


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
    return {str(p.relative_to(ROOT)): digest(p) for p in sorted((ROOT / 'src').rglob('*.m'))}


def protect():
    OUT.mkdir(exist_ok=True)
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': APPROVAL, 'approved_package': PACKAGE,
                                       'protocol': 'docs/MPC_QP_SNAPSHOT_D2_PROTOCOL.md',
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'simulations': ['run_off', 'run_on'], 'training': False,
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


def run():
    q = lambda p: str(p).replace("'", "''")
    src = sources()
    write(OUT / 'sources_at_run.json', src)
    steps, stop = [], ''
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    ok = rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')
    steps.append({'step': 'jvm_check', 'passed': ok, **rec})
    if not ok:
        stop = 'JVM_CHECK_FAILED'
    for name, capture in (('run_off', 'false'), ('run_on', 'true')):
        if stop:
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop}); continue
        d, rec = stage(name, f"addpath('{q(TEST)}');d2_case('{q(ROOT)}','{q(C1)}','{q(OUT / name)}',{capture});",
                       CASE_LIMIT)
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        ok = rec['status'] == 'RETURNED' and s.get('passed') is True
        steps.append({'step': name, 'passed': ok, 'comparison': s.get('comparison'),
                      'snapshot_count': s.get('snapshot_count'), **rec})
        if not ok:
            stop = f'{name.upper()}_NOT_IDENTICAL'
    if stop:
        steps.append({'step': 'analysis', 'status': 'NOT_STARTED', 'reason': stop})
    else:
        d, rec = stage('analysis', f"addpath('{q(TEST)}');d2_analyze('{q(ROOT)}','{q(C1)}','{q(OUT)}');", CAP)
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
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'close': close}[sys.argv[1]]()

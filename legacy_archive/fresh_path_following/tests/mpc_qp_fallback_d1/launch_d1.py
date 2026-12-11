"""Approved D1 package (docs/MPC_QP_FALLBACK_D1_PROTOCOL.md): read-only diagnosis of the C1 QP fallbacks.

Modes: protect (hash snapshot), run (one MATLAB analysis process, no simulation), close (protected check).
MATLAB wall time is recorded in one ledger capped at 900 s. Run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
C1 = ROOT / 'results/mpc_confirm_c1_20261028'
OUT = ROOT / 'results/mpc_qp_fallback_d1_20261029'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP = 900
PROTECT = ['src', 'docs', 'tests', 'results/mpc_confirm_c1_20261028', 'results/mpc_firm_m1_20261027']
APPROVAL = ('批准 D1：只读诊断 C1 失败条 mp5h_k3_s16 的已有记录，对照同场景 K2/K4 和全部 140 条 MHE 运行的迭代余量；'
            'MATLAB 只读记录不仿真、整个包 ≤ 15 分钟；不改 src、不重跑、不训练；完成后给我结论和图。')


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


def protect():
    OUT.mkdir(exist_ok=True)
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': APPROVAL,
                                       'protocol': 'docs/MPC_QP_FALLBACK_D1_PROTOCOL.md', 'matlab_wall_limit_seconds': CAP,
                                       'simulation': False, 'training': False, 'src_changed': False,
                                       'conclusion_allowed': False})
    files = {}
    for top in PROTECT:
        for p in sorted((ROOT / top).rglob('*')):
            if p.is_file() and p.name != '.DS_Store' and not str(p).startswith(str(TEST)):
                files[str(p.relative_to(ROOT))] = digest(p)
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files, f, indent=0)
    print(f'PROTECT files={len(files)}', flush=True)


def run():
    assert (Path(JAVA) / 'bin/java').is_file(), f'JRE missing at {JAVA}'
    limit = CAP - used()
    assert limit > 60, 'MATLAB budget exhausted.'
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith('analysis_attempt_'))
    d = OUT / f'analysis_attempt_{n:02d}'
    d.mkdir()
    q = lambda p: str(p).replace("'", "''")
    expr = (f"addpath('{q(TEST)}');d1_analyze('{q(ROOT)}','{q(C1)}','{q(OUT)}');")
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
    write(d / 'attempt.json', {'started_unix': began, 'elapsed_seconds': elapsed, 'exit_code': proc.returncode,
                               'timed_out': timed_out, 'wall_limit_seconds': limit})
    p = OUT / 'matlab_ledger.json'
    e = read(p) if p.exists() else []
    e.append({'name': d.name, 'seconds': elapsed, 'finished_unix': time.time()}); write(p, e)
    print(f'END {d.name}: exit={proc.returncode} timed_out={timed_out} {elapsed:.0f}s ledger {used():.0f}s', flush=True)


def close():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'matlab_ledger_seconds': used(),
                                         'expected_changed': []})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'close': close}[sys.argv[1]]()

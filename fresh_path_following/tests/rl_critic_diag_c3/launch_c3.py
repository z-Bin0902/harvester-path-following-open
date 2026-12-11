"""C3 (docs/RL_CRITIC_DIAG_C3_PROTOCOL.md): one JVM check and one MATLAB diagnostic process, ledger 3600 s, no simulation."""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
C2 = ROOT / 'results/rl_critic_diag_c2_20261104'
OUT = ROOT / 'results/rl_critic_diag_c3_20261104'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP = 3600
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


def files():
    fs = [p for top in ('src', 'results/rl_mpg_teacher_r1_20261104/bc', 'results/rl_mpg_teacher_r1_20261104/roll', 'results/rl_critic_diag_c2_20261104/diag')
          for p in sorted((ROOT / top).rglob('*')) if p.is_file() and p.name != '.DS_Store' and 'slprj' not in p.parts]
    return {str(p.relative_to(ROOT)): digest(p) for p in fs}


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
            time.sleep(0.5)
    elapsed = time.time() - began
    rec = {'exit_code': proc.returncode, 'timed_out': timed_out, 'elapsed_seconds': elapsed,
           'status': 'TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE')}
    write(d / 'attempt.json', rec)
    p = OUT / 'matlab_ledger.json'
    e = read(p) if p.exists() else []
    e.append({'name': name, 'seconds': elapsed}); write(p, e)
    print(f"END {name}: {rec['status']} {elapsed:.0f}s ledger {used():.0f}s", flush=True)
    return d, rec


def main(attempt):
    if not OUT.exists():
        OUT.mkdir()
        write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': '批准 C3', 'simulations': [],
                                           'actor_updates': 0, 'protocol': 'docs/RL_CRITIC_DIAG_C3_PROTOCOL.md',
                                           'matlab_wall_limit_seconds': CAP, 'conclusion_allowed': False})
        write(OUT / 'protected_before.json', files())
        d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                    "h=typecast(md.digest(int8('abc')),'uint8');"
                                    "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                    "lower(reshape(dec2hex(h,2)',1,[])));", 120)
        if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
            print('STOP JVM_CHECK_FAILED'); return
    d, rec = stage(attempt, f"addpath('{q(TEST)}');c3_diag('{q(ROOT)}','{q(R1)}','{q(C2)}','{q(OUT / attempt)}');", 3000)
    same = files() == read(OUT / 'protected_before.json')
    write(OUT / f'{attempt}_summary.json', {**rec, 'inputs_and_src_unchanged': same, 'matlab_ledger_seconds': used()})
    print(f'{attempt} status={rec["status"]} unchanged={same}', flush=True)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'diag')

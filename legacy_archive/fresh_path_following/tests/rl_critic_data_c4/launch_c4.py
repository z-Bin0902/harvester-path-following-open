"""Approved C4 package (docs/RL_CRITIC_DATA_C4_PROTOCOL.md): more closed-loop rollouts of the fixed R1 BC Actor,
then Critic retraining (MC B/C, TD mean target B/C) with the C3 calibration metrics.

Modes: protect, run (JVM, 180 rollouts with the critic reserve stop rule, critic stages), critic <tag> [stages...]
(disclosed redo of critic stages after a script fix; data is read only), close. MATLAB ledger 10800 s, no rollout retries.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
R1 = ROOT / 'results/rl_mpg_teacher_r1_20261104'
OUT = ROOT / 'results/rl_critic_data_c4_20261105'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 10800, 600
CRITIC = [('data', 600), ('MC', 600), ('TD_B_mean', 1500), ('TD_C_mean', 1500), ('summary', 400)]
RESERVE = sum(v for _, v in CRITIC)
PROTECT = ['src', 'init_pfcs18_params.m', 'results/rl_mpg_teacher_r1_20261104', 'results/rl_critic_diag_c2_20261104',
           'results/rl_critic_diag_c3_20261104', 'tests/frozen_fusion_evidence', 'tests/unified_four_algorithm_20261023',
           'tests/mpc_confirm_c1', 'docs/MHE_MPC_FREEZE.md', 'docs/RL_CRITIC_DATA_C4_PROTOCOL.md']
TRAIN = [1, 2, 3, 5, 6, 7, 8, 10, 11, 12, 13, 15]
VARIANTS = [(ey, ep) for ey in (-0.6, -0.3, 0.0, 0.3, 0.6) for ep in (-8.0, 0.0, 8.0)]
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


def walk(path):
    # stat-based recursion: rglob/os.walk can misreport directories on this volume
    if os.path.isfile(path):
        yield path
        return
    for name in sorted(os.listdir(path)):
        p = os.path.join(path, name)
        if name == '.DS_Store' or name == 'slprj':
            continue
        if os.path.isdir(p):
            yield from walk(p)
        elif os.path.isfile(p):
            yield p


def files(tops):
    return {os.path.relpath(p, ROOT): digest(p) for top in tops for p in walk(str(ROOT / top))}


def protect():
    OUT.mkdir()
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': '批准 C4', 'actor_updates': 0,
                                       'policy': str(R1.relative_to(ROOT) / 'bc/bc_policy.mat'),
                                       'protocol': 'docs/RL_CRITIC_DATA_C4_PROTOCOL.md', 'planned_rollouts': 180,
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'critic_stage_limits_seconds': dict(CRITIC), 'src_changed': [],
                                       'conclusion_allowed': False})
    snap = files(PROTECT)
    write(OUT / 'protected_before.json', snap)
    print(f'PROTECT files={len(snap)}', flush=True)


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


def critic(tag, stages):
    steps = []
    for name, limit in CRITIC:
        if name not in stages:
            continue
        if name != 'data' and not (OUT / 'critic/dataset.mat').exists():
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': 'NO_DATASET'}); continue
        d, rec = stage(f'critic_{tag}_{name}', f"addpath('{q(TEST)}');c4_critic('{q(ROOT)}','{q(R1)}','{q(OUT)}',"
                                               f"\"{name}\");", limit)
        steps.append({'step': name, **rec})
    return steps


def run():
    src = files(['src'])
    steps, stop = [], ''
    d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                "h=typecast(md.digest(int8('abc')),'uint8');"
                                "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                "lower(reshape(dec2hex(h,2)',1,[])));", 120)
    if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
        stop = 'JVM_CHECK_FAILED'
    policy = R1 / 'bc' / 'bc_policy.mat'
    for v, (ey, ep) in enumerate(VARIANTS, 1):
        for n in TRAIN:
            name = f'roll/train_s{n:02d}_v{v:02d}'
            if stop:
                steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop}); continue
            if CAP - used() < RESERVE + CASE_LIMIT:
                steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': 'BUDGET_RESERVED_FOR_CRITIC'}); continue
            d, rec = stage(name, f"addpath('{q(TEST)}');c4_case('{q(ROOT)}','{q(policy)}','{q(OUT / name)}',"
                                 f"{n},{v},{ey!r},{ep!r});", CASE_LIMIT)
            s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
            steps.append({'step': name, 'scene': n, 'variant': v, 'ey_m': ey, 'epsi_deg': ep,
                          'passed': rec['status'] == 'RETURNED' and s.get('passed') is True,
                          'termination': s.get('termination'), 'complete': s.get('complete'),
                          'transitions': s.get('transitions'), 'full_rmse_m': s.get('full_rmse_m'),
                          'peak_m': s.get('peak_m'), 'outcome': s.get('outcome'), **rec})
    if not stop:
        steps += critic('a1', [n for n, _ in CRITIC])
    write(OUT / 'run_summary.json', {'steps': steps, 'stop_reason': stop, 'src_unchanged_during_run': files(['src']) == src,
                                     'matlab_ledger_seconds': used(), 'cap_seconds': CAP})
    print(f'RUN stop={stop!r} ledger={used():.0f}s', flush=True)


def close():
    before = read(OUT / 'protected_before.json')
    now = files(PROTECT)
    changed = sorted(k for k, v in before.items() if now.get(k) != v)
    added = sorted(set(now) - set(before))
    write(OUT / 'protected_check.json', {'files': len(before), 'files_now': len(now), 'changed_or_missing': changed,
                                         'added': added, 'passed': changed == [] and added == [],
                                         'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)}/{len(now)} changed={changed} added={added} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    if sys.argv[1] == 'critic':
        print(json.dumps(critic(sys.argv[2], sys.argv[3:]), indent=1))
    else:
        {'protect': protect, 'run': run, 'close': close}[sys.argv[1]]()

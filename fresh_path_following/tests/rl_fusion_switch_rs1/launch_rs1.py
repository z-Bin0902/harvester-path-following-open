"""Approved RS1 package (docs/RL_FUSION_SWITCH_RS1_PROTOCOL.md): the adopted-policy entry src/rl_adopted_policy.m and two
additive fusion actions. Static diff, no-simulation unit checks, RF1 two-case regression and one 10 s fusion short loop.
On any failed check the two src changes are reverted from the backup.

Modes: protect (before the src edit), run. MATLAB ledger 900 s, 300 s per process, no retries.
"""
from pathlib import Path
import csv, difflib, hashlib, json, math, os, shutil, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/rl_fusion_switch_rs1_20261116'
R4 = ROOT / 'results/rl_bc_coverage_r4_20261112'
POLICY = R4 / 'bc_M_s04/bc_policy.mat'
RUNNER = ROOT / 'src/fusion_shared_rl_scenario_runner.m'
NEWFILE = ROOT / 'src/rl_adopted_policy.m'
BACKUP = OUT / 'backup/fusion_shared_rl_scenario_runner.m'
CHANGED = {'src/fusion_shared_rl_scenario_runner.m', 'src/rl_adopted_policy.m'}
SRC_AGG_RF1 = '2abd15d44ca1bab33c22998d21c0917d2fc603f6fb6460ad4ec9321d377ea25f'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, CASE_LIMIT = 900, 300
PROTECT = ['src', 'init_pfcs18_params.m', 'tests', 'docs', 'results/rl_bc_coverage_r4_20261112',
           'results/rl_candidate_freeze_rf1_20261115', 'results/rl_td3_preview_training/small_joint_20260914_212745_527',
           'results/fusion_td3_frozen_critic_training/train_20260928_084108_227',
           'results/frozen_fusion_mhe_evidence_20261021/prepared.mat']
REG = (4, 13)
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
        if name in ('.DS_Store', 'slprj') or os.path.abspath(p) == str(TEST):
            continue
        if os.path.isdir(p):
            yield from walk(p)
        elif os.path.isfile(p):
            yield p


def files(tops):
    return {os.path.relpath(p, ROOT): digest(p) for top in tops for p in walk(str(ROOT / top))}


def aggregate(m):
    return hashlib.sha256(''.join(f'{k}:{v}\n' for k, v in sorted(m.items())).encode()).hexdigest()


def src_map():
    return files(['src', 'init_pfcs18_params.m'])


def protect():
    assert not NEWFILE.exists(), 'src/rl_adopted_policy.m already exists.'
    OUT.mkdir()
    BACKUP.parent.mkdir()
    shutil.copyfile(RUNNER, BACKUP)
    for name in ('CURRENT_STATUS.md', 'RL_CANDIDATE_FREEZE.md'):
        shutil.copyfile(ROOT / 'docs' / name, OUT / 'backup' / name)
    before = src_map()
    agg = aggregate(before)
    write(OUT / 'src_before.json', {'files': before, 'aggregate_sha256': agg, 'equals_rf1': agg == SRC_AGG_RF1})
    assert agg == SRC_AGG_RF1, 'src differs from the RF1 freeze before the edit.'
    assert digest(BACKUP) == digest(RUNNER)
    write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': 'Approve RS1',
                                       'protocol': 'docs/RL_FUSION_SWITCH_RS1_PROTOCOL.md', 'src_changes': sorted(CHANGED),
                                       'matlab_wall_limit_seconds': CAP, 'case_wall_limit_seconds': CASE_LIMIT,
                                       'revert_on_failure': True, 'conclusion_allowed': False})
    snap = files(PROTECT)
    write(OUT / 'protected_before.json', snap)
    print(f'PROTECT files={len(snap)} src_aggregate={agg[:8]}', flush=True)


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


def csv_numeric(p):
    rows = list(csv.reader(open(p)))
    head, body = rows[0], rows[1:]
    cols = []
    for j, h in enumerate(head):
        try:
            cols.append((h, [float(r[j]) for r in body]))
        except ValueError:
            continue
    return head, cols, len(body)


def regression_compare(new_dir, old_dir):
    out = {'new': os.path.relpath(new_dir, ROOT), 'old': os.path.relpath(old_dir, ROOT)}
    worst = 0.0
    for name in ('truth.csv', 'series.csv'):
        a, b = new_dir / name, old_dir / name
        if not (a.exists() and b.exists()):
            out[name] = {'present': False}; worst = math.inf; continue
        ha, ca, na = csv_numeric(a); hb, cb, nb = csv_numeric(b)
        rec = {'present': True, 'rows': [na, nb], 'header_equal': ha == hb, 'columns': len(ca)}
        if ha != hb or na != nb or len(ca) != len(cb):
            rec['max_abs_diff'] = None; worst = math.inf
        else:
            d = max((abs(x - y) for (_, u), (_, v) in zip(ca, cb) for x, y in zip(u, v)), default=0.0)
            rec['max_abs_diff'] = d; worst = max(worst, d)
        out[name] = rec
    out['max_abs_diff'] = None if math.isinf(worst) else worst
    out['passed'] = worst == 0.0
    return out


def static_check():
    old = BACKUP.read_text().splitlines(keepends=True)
    new = RUNNER.read_text().splitlines(keepends=True)
    ops = difflib.SequenceMatcher(a=old, b=new, autojunk=False).get_opcodes()
    inserted = [''.join(new[j1:j2]) for tag, i1, i2, j1, j2 in ops if tag == 'insert']
    only_insert = all(tag in ('equal', 'insert') for tag, *_ in ops)
    before = read(OUT / 'src_before.json')['files']
    after = src_map()
    changed = sorted(k for k in set(before) | set(after) if before.get(k) != after.get(k))
    r = {'runner_only_insertions': only_insert, 'old_lines': len(old), 'new_lines': len(new),
         'inserted_blocks': inserted, 'src_changed_files': changed, 'new_file_present': NEWFILE.exists(),
         'passed': only_insert and bool(inserted) and set(changed) == CHANGED and NEWFILE.exists()}
    write(OUT / 'static.json', r)
    return r['passed']


def protected_check():
    before = read(OUT / 'protected_before.json')
    after = files(PROTECT)
    changed = sorted(k for k in before if k in after and before[k] != after[k])
    missing = sorted(k for k in before if k not in after)
    added = sorted(k for k in after if k not in before)
    unexpected = [k for k in changed + missing + added if k not in CHANGED]
    r = {'files_before': len(before), 'files_after': len(after), 'changed': changed, 'missing': missing,
         'added': added, 'unexpected': unexpected, 'passed': not unexpected}
    write(OUT / 'protected_check.json', r)
    return r['passed']


def revert():
    shutil.copyfile(BACKUP, RUNNER)
    if NEWFILE.exists():
        NEWFILE.unlink()
    agg = aggregate(src_map())
    r = {'reverted': True, 'src_aggregate_sha256': agg, 'equals_before': agg == SRC_AGG_RF1}
    write(OUT / 'revert.json', r)
    print(f"REVERT src_aggregate={agg[:8]} equals_before={r['equals_before']}", flush=True)


def run():
    steps, stop = [], ''
    if not static_check():
        stop = 'STATIC_CHECK_FAILED'
    if not stop:
        d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                    "h=typecast(md.digest(int8('abc')),'uint8');"
                                    "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                    "lower(reshape(dec2hex(h,2)',1,[])));", 120)
        if not (rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')):
            stop = 'JVM_CHECK_FAILED'

    def go(name, expr, check):
        nonlocal stop
        if stop:
            steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop}); return
        if CAP - used() < 90:
            stop = 'BUDGET'; steps.append({'step': name, 'status': 'NOT_STARTED', 'reason': stop}); return
        d, rec = stage(name, expr, CASE_LIMIT)
        ok, detail = check(d)
        steps.append({'step': name, 'passed': ok, **detail, **rec})
        if not ok:
            stop = f'{name.upper()}_FAILED'

    def unit_ok(d):
        u = read(d / 'unit.json') if (d / 'unit.json').exists() else {}
        return bool(u.get('passed')), {'unit_passed': u.get('passed')}

    def reg_ok(n):
        def f(d):
            r = regression_compare(d, R4 / f'roll_M_s04/c1_s{n:02d}')
            write(d / 'regression.json', r)
            return r['passed'], {'max_abs_diff': r['max_abs_diff']}
        return f

    def smoke_ok(d):
        s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
        return bool(s.get('passed')), {k: s.get(k) for k in ('completed', 'max_observation_error', 'max_action_error_m_s04',
                                                            'max_action_error_old_actor', 'passed')}

    go('unit', f"addpath('{q(TEST)}');rs1_unit('{q(ROOT)}','{q(OUT / 'unit')}');", unit_ok)
    for n in REG:
        go(f'regression/c1_s{n:02d}', f"addpath('{q(ROOT / 'tests/rl_bc_coverage_r4')}');r4_case('{q(ROOT)}','{q(POLICY)}',"
                                      f"'{q(OUT / f'regression/c1_s{n:02d}')}',\"c1\",{n},1);", reg_ok(n))
    go('smoke', f"addpath('{q(TEST)}');rs1_smoke('{q(ROOT)}','{q(OUT / 'smoke')}');", smoke_ok)
    prot = protected_check()
    if not prot and not stop:
        stop = 'PROTECTED_CHECK_FAILED'
    after = src_map()
    write(OUT / 'src_hashes.json', after)
    crit = {'stop_reason': stop, 'passed': not stop, 'steps': steps, 'protected_passed': prot,
            'src_aggregate_sha256_after_change': aggregate(after), 'src_files_after_change': len(after),
            'shared_rl_files': sum(1 for k in after if k.startswith('src/+shared_rl/')),
            'matlab_ledger_seconds': used(), 'cap_seconds': CAP, 'conclusion_allowed': False}
    write(OUT / 'criteria.json', crit)
    print(f"RUN stop={stop!r} ledger={used():.0f}s", flush=True)
    if stop:
        revert()


if __name__ == '__main__':
    {'protect': protect, 'run': run}[sys.argv[1]]()

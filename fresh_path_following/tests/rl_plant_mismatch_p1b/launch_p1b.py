"""Approved P1b package (docs/RL_PLANT_MISMATCH_P1B_PROTOCOL.md): M-s04, MHE-MPC and fixed MPC on the 16 C1 scenes
with the Plant tyres softened to rhoCalpha 0.94 (the softest value inside the MPC runner's |Calpha0|/Fz0 domain);
controllers keep the C1 K0 nominal model. Derived from tests/rl_plant_mismatch_pm1/launch_pm1.py.

Modes: protect, run. Run: zero-MATLAB preflight, JVM check, K0 reference extraction, 3 regressions, a wiring gate
of four scene-1 runs, the remaining matrix, read-only metrics, figures, protected-file check.
MATLAB ledger 7200 s, 900 s per process, no new simulation when less than 600 s remain, no retries. src is not
edited: the protected check expects zero changed files. Run under caffeinate.
"""
from pathlib import Path
import csv, hashlib, json, math, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/rl_plant_mismatch_p1b_20261118'
PM1T = ROOT / 'tests/rl_plant_mismatch_pm1'
REUSED = {'pm1_meta.m': '65295fcbe724e376214e317d0e2a631a576bdbfe638249768bf3a7693b92a2b3',
          'pm1_refs.m': '5252a8bc864a3ab96f70e293b0f2810f693dc773599259bba1476b25d784a762',
          'pm1_regcmp.m': 'cc610c250fe8a55e5e211f4554235f9333c92ffcf857f214df00774ca8884a37'}
R4 = ROOT / 'results/rl_bc_coverage_r4_20261112'
POLICY = R4 / 'bc_M_s04/bc_policy.mat'
POLICY_SHA = '3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'
C1 = ROOT / 'results/mpc_confirm_c1_20261028/matrix'
FROZEN = ROOT / 'results/mhe_mpc_freeze_j1_20261104/extract/frozen_config.json'
SRC_ALLOWED = {'2abd15d44ca1bab33c22998d21c0917d2fc603f6fb6460ad4ec9321d377ea25f': 'RF1/current',
               '0e70df5d': 'RS1b (prefix, recorded in RS1 src_hashes.json)'}
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
CAP, RESERVE, CASE_LIMIT = 7200, 600, 900
JVM_OK = 'JVM 17.0.20.1+1 SHA ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad'
PROTECT = ['src', 'init_pfcs18_params.m', 'tests', 'docs', 'results/rl_bc_coverage_r4_20261112',
           'results/mpc_confirm_c1_20261028', 'results/mhe_mpc_freeze_j1_20261104',
           'results/mhe_actuator_stage2_20261024/peff_attempt_01', 'results/frozen_fusion_mhe_evidence_20261021/prepared.mat',
           'results/rl_candidate_freeze_rf1_20261115', 'results/rl_plant_mismatch_pm1_20261117']
SPEED = {n: (.8, 1.0, 1.25, 2.0)[(n - 1) % 4] for n in range(1, 17)}
FAST = {n for n in SPEED if SPEED[n] > 1.5}
PLANT_RHO, NOMINAL_RHO = 0.94, 1.1
COND = 'P1B'
APPROVAL = '批准 P1b'
q = lambda p: str(p).replace("'", "''")


def arms(n):
    return ('RL', 'MP5H', 'F') if n in FAST else ('RL', 'MPG', 'F', 'FG')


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


def src_ok(agg):
    return any(agg.startswith(k) for k in SRC_ALLOWED)


def protect():
    OUT.mkdir()
    (OUT / 'backup').mkdir()
    (OUT / 'backup/CURRENT_STATUS.md').write_bytes((ROOT / 'docs/CURRENT_STATUS.md').read_bytes())
    src = files(['src', 'init_pfcs18_params.m'])
    agg = aggregate(src)
    write(OUT / 'src_before.json', {'files': src, 'aggregate_sha256': agg, 'allowed': src_ok(agg)})
    write(OUT / 'authorization.json', {
        'user_approved': True, 'approval_text': APPROVAL, 'protocol': 'docs/RL_PLANT_MISMATCH_P1B_PROTOCOL.md',
        'conditions': {COND: 'Plant rhoCalpha 0.94 (empty), MPC controller_calpha_scale 1.1/0.94'},
        'runs': sum(len(arms(n)) for n in SPEED), 'matlab_total_wall_limit_seconds': CAP,
        'simulation_reserve_seconds': RESERVE, 'case_limit_seconds': CASE_LIMIT, 'automatic_retry': False,
        'training': False, 'src_changed': False, 'plant_code_changed': False, 'conclusion_allowed': False})
    snap = files(PROTECT)
    write(OUT / 'protected_before.json', snap)
    print(f'PROTECT files={len(snap)} src_aggregate={agg[:8]} allowed={src_ok(agg)}', flush=True)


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


def block(lines, first, count):
    i = next(k for k, s in enumerate(lines) if s.strip() == first.strip())
    return [s.strip() for s in lines[i:i + count]]


def static_check():
    c1 = (ROOT / 'tests/mpc_confirm_c1/c1_case.m').read_text().splitlines()
    pm = (TEST / 'p1b_case.m').read_text().splitlines()
    out = {}
    for tag, lo, hi in (('levels', 20, 22), ('mpc_options', 30, 49)):
        ref = [s.strip() for s in c1[lo - 1:hi]]
        try:
            got = block(pm, c1[lo - 1], len(ref))
        except StopIteration:
            got = []
        out[tag] = {'c1_lines': [lo, hi], 'equal': got == ref}
    out['passed'] = all(v['equal'] for v in out.values())
    return out


def preflight():
    r = {'policy_sha256': digest(POLICY)}
    r['policy_ok'] = r['policy_sha256'] == POLICY_SHA
    agg = aggregate(files(['src', 'init_pfcs18_params.m']))
    r['src_aggregate_sha256'] = agg; r['src_ok'] = src_ok(agg)
    missing = []
    for n in SPEED:
        need = [R4 / f'roll_M_s04/c1_s{n:02d}', C1 / f'f_k0_s{n:02d}']
        need += [C1 / f'mp5h_k0_s{n:02d}'] if n in FAST else [C1 / f'mpg_k0_s{n:02d}', C1 / f'fg_k0_s{n:02d}']
        for d in need:
            for f in ('summary.json', 'run.mat', 'series.csv'):
                if not (d / f).exists():
                    missing.append(str((d / f).relative_to(ROOT)))
    r['missing_records'] = missing
    fz = read(FROZEN)
    r['frozen_config_consistent'] = bool(fz.get('consistent'))
    r['static'] = static_check()
    r['java_present'] = Path(JAVA).is_dir()
    r['reused_helpers'] = {k: digest(PM1T / k) == v for k, v in REUSED.items()}
    r['passed'] = (r['policy_ok'] and r['src_ok'] and not missing and r['frozen_config_consistent']
                   and r['static']['passed'] and r['java_present'] and all(r['reused_helpers'].values()))
    write(OUT / 'preflight.json', r)
    print(f"PREFLIGHT passed={r['passed']} src={agg[:8]} missing={len(missing)} static={r['static']['passed']}", flush=True)
    return r['passed']


def csv_numeric(p):
    rows = list(csv.reader(open(p)))
    head, body = rows[0], rows[1:]
    cols = []
    for j, h in enumerate(head):
        try:
            cols.append((h, [float(x[j]) for x in body]))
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


def rel_equal(a, b, tol=1e-12):
    return abs(a - b) <= tol * max(abs(b), 1.0)


def declaration_check(cond, arm, d):
    p = d / 'declaration.json'
    if not p.exists():
        return {'passed': False, 'reason': 'NO_DECLARATION'}
    x = read(p); fz = read(FROZEN); out = {}
    plant = x.get('plant') or {}
    out['plant'] = (cond == COND and x.get('load_id') == 'empty'
                    and rel_equal(x['plant_override'].get('rhoCalpha', 0), PLANT_RHO)
                    and rel_equal(plant.get('rho_calpha_plant_over_controller', 0), PLANT_RHO / NOMINAL_RHO))
    if arm == 'RL':
        rc = x.get('run_context') or {}
        out['run_context'] = (rc.get('training_exploration') is False and rc.get('plant_solver') == 'ode15s'
                              and rc.get('controller_interface') == 'ORIGINAL')
    else:
        sh = dict(x['shadow']); ctx = x['run_context']
        k0 = next(m['actuator'] for m in fz['mismatch_levels'] if m['mismatch'] == 'K0')
        out['actuator_k0'] = sh.pop('mpc_actuator_parameters', None) == k0
        scale = sh.pop('controller_calpha_scale', None)
        out['calpha_scale'] = scale is not None and rel_equal(scale, NOMINAL_RHO / PLANT_RHO)
        W = fz['run_context']['weights']
        if arm in ('MPG', 'MP5H'):
            ws = sh.pop('mpc_weight_schedule', None)
            out['weight_schedule'] = (ws == fz['mpg_low_speed_addition']['mpc_weight_schedule']) if arm == 'MPG' else ws is None
            out['options_equal_j1'] = sh == fz['mp5h_controller_options']
            out['run_context_equal_j1'] = ctx == fz['run_context']
        else:
            out['options_equal_c1'] = sh == {'enabled': False, 'mode': 'M0', 'mpc_actuator_model': 'second',
                                             'mpc_reference_model': 'steady_state_blend'}
            expect = dict(W)
            if arm == 'FG':
                expect.update(qEy=math.sqrt(2) * W['qEy'], qEpsi=math.sqrt(2) * W['qEpsi'], rDu=W['rDu'] / math.sqrt(2))
            cw = ctx.get('weights') or {}
            out['weights_equal_c1'] = set(cw) == set(expect) and all(rel_equal(cw[k], expect[k]) for k in expect)
            out['run_context_labels'] = (ctx.get('tuning_set_id') == fz['run_context']['tuning_set_id']
                                         and ctx.get('phase') == fz['run_context']['phase']
                                         and ctx.get('candidate_id') == ('gentle_tracking_g2' if arm == 'FG' else 'gentle_tracking'))
    out['passed'] = all(out.values())
    return out


def case_name(cond, arm, n):
    return f'matrix/{cond.lower()}_{arm.lower()}_s{n:02d}'


def run_case(cond, arm, n, log):
    name = case_name(cond, arm, n)
    expr = (f"addpath('{q(PM1T)}','{q(TEST)}');p1b_case('{q(ROOT)}','{q(OUT / name)}','{q(OUT / 'refs/k0_meta.mat')}',"
            f"\"{cond}\",\"{arm}\",{n});")
    d, rec = stage(name, expr, CASE_LIMIT)
    s = read(d / 'summary.json') if (d / 'summary.json').exists() else {}
    w = s.get('wiring') or {}
    entry = {'case': name, 'condition': cond, 'arm': arm, 'scene': n, **rec,
             'execution_status': s.get('execution_status'), 'analysis_status': s.get('analysis_status'),
             'outcome': s.get('outcome'), 'full_rmse_m': s.get('full_rmse_m'), 'peak_m': s.get('peak_m'),
             'runner_execution_status': (s.get('runner') or {}).get('execution_status'),
             'runner_reason': (s.get('runner') or {}).get('skip_reason') or (s.get('runner') or {}).get('error_message'),
             'wiring_passed': w.get('passed'), 'declaration': declaration_check(cond, arm, d)}
    log.append(entry); write(OUT / 'matrix_runs.json', log)
    print(f"CASE {name} {entry['execution_status']} {entry['analysis_status']} {entry['outcome']} "
          f"wiring={entry['wiring_passed']} decl={entry['declaration']['passed']}", flush=True)
    return entry


def protected_check():
    before = read(OUT / 'protected_before.json')
    after = files(PROTECT)
    changed = sorted(k for k in before if k in after and before[k] != after[k])
    missing = sorted(k for k in before if k not in after)
    added = sorted(k for k in after if k not in before)
    r = {'files_before': len(before), 'files_after': len(after), 'changed': changed, 'missing': missing,
         'added': added, 'passed': not (changed or missing or added)}
    write(OUT / 'protected_check.json', r)
    return r['passed']


def run():
    began = time.time(); stop = ''; steps = []; log = []; gates = {}
    if not preflight():
        stop = 'PREFLIGHT_FAILED'
    if not stop:
        d, rec = stage('jvm_check', "md=java.security.MessageDigest.getInstance('SHA-256');"
                                    "h=typecast(md.digest(int8('abc')),'uint8');"
                                    "fprintf('JVM %s SHA %s\\n',char(java.lang.System.getProperty('java.runtime.version')),"
                                    "lower(reshape(dec2hex(h,2)',1,[])));", 120)
        ok = rec['status'] == 'RETURNED' and JVM_OK in (d / 'console.log').read_text(errors='replace')
        steps.append({'step': 'jvm_check', 'passed': ok, **rec})
        if not ok:
            stop = 'JVM_CHECK_FAILED'
    if not stop:
        d, rec = stage('refs', f"addpath('{q(PM1T)}');pm1_refs('{q(ROOT)}','{q(OUT / 'refs')}');", 600)
        ok = rec['status'] == 'RETURNED' and 'REFS_FINISH count=60' in (d / 'console.log').read_text(errors='replace') \
            and (d / 'k0_meta.mat').exists()
        steps.append({'step': 'refs', 'passed': ok, **rec})
        if not ok:
            stop = 'REFS_FAILED'
    regs = [('regression/rl_c1_s04', f"addpath('{q(ROOT / 'tests/rl_bc_coverage_r4')}');r4_case('{q(ROOT)}','{q(POLICY)}',"
                                     f"'{q(OUT / 'regression/rl_c1_s04')}',\"c1\",4,1);", None)]
    for arm, n in (('MPG', 1), ('MP5H', 16)):
        nm = f'regression/{arm.lower()}_k0_s{n:02d}'
        regs.append((nm, f"addpath('{q(ROOT / 'tests/mpc_confirm_c1')}','{q(PM1T)}');"
                         f"c1_case('{q(ROOT)}','{q(OUT)}','{q(OUT / nm)}',\"{arm}\",\"K0\",{n});"
                         f"pm1_regcmp('{q(OUT / nm)}','{q(C1 / f'{arm.lower()}_k0_s{n:02d}')}');",
                     C1 / f'{arm.lower()}_k0_s{n:02d}'))
    for nm, expr, old in regs:
        if stop:
            steps.append({'step': nm, 'status': 'NOT_STARTED', 'reason': stop}); continue
        d, rec = stage(nm, expr, CASE_LIMIT)
        if old is None:
            r = regression_compare(d, R4 / 'roll_M_s04/c1_s04'); write(d / 'regression_csv.json', r)
            ok, detail = r['passed'], {'max_abs_diff': r['max_abs_diff']}
        else:
            r = read(d / 'regression.json') if (d / 'regression.json').exists() else {}
            ok, detail = bool(r.get('passed')), {k: v for k, v in r.items() if k.endswith('difference')}
        steps.append({'step': nm, 'passed': ok, **detail, **rec})
        if not ok:
            stop = f'REGRESSION_FAILED:{nm}'
    active = []
    if not stop:
        for cond in (COND,):
            entries = []
            for arm in arms(1):
                if CAP - used() < RESERVE:
                    stop = 'BUDGET'; break
                entries.append(run_case(cond, arm, 1, log))
            ok = len(entries) == 4 and all(e['execution_status'] == 'COMPLETED' and e['analysis_status'] == 'COMPLETED'
                                           and e['wiring_passed'] is True and e['declaration']['passed'] for e in entries)
            gates[cond] = {'passed': ok, 'runs': [e['case'] for e in entries]}
            write(OUT / 'gates.json', gates)
            print(f'GATE {cond} passed={ok}', flush=True)
            if ok:
                active.append(cond)
            if stop:
                break
    for cond in active:
        for n in range(2, 17):
            for arm in arms(n):
                if CAP - used() < RESERVE:
                    stop = stop or 'BUDGET'; break
                run_case(cond, arm, n, log)
            if stop:
                break
        if stop:
            break
    metrics = {}
    if gates:
        p = subprocess.run([sys.executable, '-I', str(TEST / 'p1b_metrics.py'), str(ROOT), str(OUT)],
                           capture_output=True, text=True)
        (OUT / 'metrics_console.log').write_text(p.stdout + p.stderr)
        metrics = {'exit_code': p.returncode}
        steps.append({'step': 'metrics', 'passed': p.returncode == 0})
        if p.returncode == 0 and CAP - used() > 120:
            d, rec = stage('figures_run', f"addpath('{q(TEST)}');p1b_figures('{q(ROOT)}','{q(OUT)}');", 300)
            steps.append({'step': 'figures', 'passed': rec['status'] == 'RETURNED' and
                          'FIGURES_FINISH' in (d / 'console.log').read_text(errors='replace'), **rec})
    prot = protected_check()
    src_after = aggregate(files(['src', 'init_pfcs18_params.m']))
    summary = {'stop_reason': stop, 'gates': gates, 'active_conditions': active, 'steps': steps,
               'matrix_runs': len(log), 'completed': sum(1 for e in log if e['execution_status'] == 'COMPLETED'),
               'skipped_or_no_trajectory': sum(1 for e in log if e['analysis_status'] == 'NO_TRAJECTORY'),
               'wiring_failed': sum(1 for e in log if e['wiring_passed'] is not True),
               'declaration_failed': sum(1 for e in log if not e['declaration']['passed']),
               'metrics': metrics, 'protected_passed': prot, 'src_aggregate_after': src_after,
               'src_unchanged': src_after == read(OUT / 'src_before.json')['aggregate_sha256'],
               'matlab_ledger_seconds': used(), 'cap_seconds': CAP, 'wall_seconds': time.time() - began,
               'conclusion_allowed': False}
    write(OUT / 'run_summary.json', summary)
    print(f"RUN stop={stop!r} runs={len(log)} ledger={used():.0f}s protected={prot}", flush=True)


if __name__ == '__main__':
    {'protect': protect, 'run': run, 'preflight': preflight}[sys.argv[1]]()

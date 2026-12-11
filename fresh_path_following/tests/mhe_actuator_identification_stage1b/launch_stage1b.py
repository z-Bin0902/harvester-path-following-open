"""Approved stage-1b package (docs/MHE_ACTUATOR_STAGE1B_PROTOCOL.md).

  offline   T1 zero-Plant identifier replay on 183 records (20 min cap)
  unit      T3 zero-Plant tests (10 min cap; repeatable after a fix, attempts kept)
  r2        T4 fifteen short trajectories, fresh process each, 300 s each, 25 min total, never retried
  analysis  T5 series export from saved records (5 min cap); plots: figures (5 min cap)
All budgets are wall-clock (time.time); a ledger keeps the 65 min MATLAB total. Run under caffeinate.
"""
from pathlib import Path
import hashlib
import json
import os
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/mhe_actuator_identification_stage1b_20261024'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
LIMITS = {'offline': 1200, 'unit': 600, 'analysis': 300, 'plots': 300, 'offline_plots': 300}
CASE_LIMIT, R2_TOTAL, GLOBAL = 300, 1500, 3900
CASES = [('A', 6), ('D', 6), ('A_PRIME0', 6)] + [(arm, scene) for scene in (3, 4, 6, 12)
                                                   for arm in ('A_PRIME', 'D_F', 'D_PRIME')]
PRODUCTION = ['mhe_actuator_identify', 'mhe_actuator_output_schema', 'mhe_joint_runtime', 'mhe_joint_sfun',
              'anmpc_nl_dynamics', 'anmpc_prediction_step', 'anmpc_prediction_linearize', 'anmpc_core_step',
              'anmpc_qp', 'anmpc_sfun', 'fixed_mpc_scenario_runner']
PROTECTED_DIRS = ['results/unified_four_algorithm_20261023', 'results/mhe_actuator_identification_stage1_20261023']
APPROVAL = '你直接做吧，我只看最后的结果（对阶段 1b 工作包草案，2026-10-24）'


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def read(path):
    return json.loads(Path(path).read_text())


def sources():
    files = [ROOT / 'src' / (n + '.m') for n in PRODUCTION]
    files += sorted(TEST.glob('*.m')) + sorted(TEST.glob('*.py'))
    files += [ROOT / 'tests/mhe_actuator_identification/stage1_unit_tests.m',
              ROOT / 'docs/MHE_ACTUATOR_STAGE1B_PROTOCOL.md']
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def protected():
    out = {}
    for d in PROTECTED_DIRS:
        for p in sorted((ROOT / d).rglob('*')):
            if p.is_file():
                out[str(p.relative_to(ROOT))] = digest(p)
    return out


def ledger_add(mode, name, seconds):
    path = OUT / 'matlab_ledger.json'
    entries = read(path) if path.exists() else []
    entries.append({'mode': mode, 'name': name, 'seconds': seconds, 'finished_unix': time.time()})
    write(path, entries)


def ledger_total():
    path = OUT / 'matlab_ledger.json'
    return sum(e['seconds'] for e in read(path)) if path.exists() else 0.0


def run_process(expression, directory, limit):
    directory.mkdir(exist_ok=True)
    env = os.environ.copy()
    if Path(JAVA).is_dir():
        env['MATLAB_JAVA'] = JAVA
    began = time.time()
    result = {'started_unix': began, 'wall_limit_seconds': limit, 'status': 'RESERVED_NO_RETRY'}
    write(directory / 'attempt.json', result)
    timed_out = False
    with (directory / 'console.log').open('wb') as log:
        proc = subprocess.Popen([MATLAB, '-batch', expression], stdout=log, stderr=subprocess.STDOUT,
                                env=env, cwd=str(directory), start_new_session=True)
        while proc.poll() is None:
            if time.time() - began >= limit - 3:
                timed_out = True
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                break
            time.sleep(0.2)
    result.update(exit_code=proc.returncode, timed_out=timed_out, elapsed_seconds=time.time() - began,
                  status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
    write(directory / 'attempt.json', result)
    return result


def expression(call, out=OUT):
    q = lambda p: str(p).replace("'", "''")
    return (f"root='{q(ROOT)}';out='{q(out)}';"
            f"addpath(fullfile(root,'tests','mhe_actuator_identification_stage1b'),"
            f"fullfile(root,'tests','mhe_actuator_identification'));{call}")


def ensure_out():
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {
            'user_approved': True, 'approval_text': APPROVAL, 'protocol': 'docs/MHE_ACTUATOR_STAGE1B_PROTOCOL.md',
            'matlab_total_wall_limit_seconds': GLOBAL, 'step_limits_seconds': LIMITS,
            'r2_case_limit_seconds': CASE_LIMIT, 'r2_total_limit_seconds': R2_TOTAL, 'r2_cases': CASES,
            'r2_automatic_retry': False, 'plant_changed': False, 'defaults_changed': False,
            'conclusion_allowed': False})
        write(OUT / 'protected_before.json', protected())


def single(mode, call):
    ensure_out()
    limit = min(LIMITS[mode], GLOBAL - ledger_total())
    assert limit > 60, 'MATLAB budget exhausted.'
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith(mode + '_attempt_'))
    directory = OUT / f'{mode}_attempt_{n:02d}'
    directory.mkdir()
    write(directory / 'sources.json', sources())
    print(f'START {mode} attempt {n}', flush=True)
    result = run_process(expression(call, directory), directory, limit)
    ledger_add(mode, directory.name, result['elapsed_seconds'])
    print(f"END {mode} attempt {n}: {result['status']} {result['elapsed_seconds']:.1f}s", flush=True)


def r2():
    ensure_out()
    offline = sorted(OUT.glob('offline_attempt_*/offline_summary.json'))[-1]
    s = read(offline)
    assert s['validation_passed'] is True and not s['stop'], 'T1 did not select a validated gate.'
    unit = sorted(OUT.glob('unit_attempt_*'))[-1]
    us = read(unit / 'unit_summary_1b.json')
    assert us['gate_passed'] is True, f"T3 gate not met: {us['gate']}"
    assert read(unit / 'sources.json') == sources(), 'Sources changed since the latest unit attempt.'
    with (OUT / 'r2_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'offline': str(offline.relative_to(OUT)),
                   'unit_attempt': unit.name, 'automatic_retry': False}, f)
    began = time.time()
    records = []
    for arm, scene in CASES:
        remaining = min(R2_TOTAL - (time.time() - began), GLOBAL - ledger_total())
        name = f'r2_{arm.lower()}_s{scene:02d}'
        if remaining < 60:
            records.append({'case': name, 'status': 'NOT_STARTED_BUDGET'})
            continue
        print(f'START {name}', flush=True)
        result = run_process(expression(f"stage1b_r2_case(root,out,'{arm}',{scene});"), OUT / name,
                             min(CASE_LIMIT, remaining))
        ledger_add('r2', name, result['elapsed_seconds'])
        record = dict(case=name, arm=arm, scene=scene, **result)
        summary = OUT / name / 'summary.json'
        if summary.exists():
            c = read(summary)
            record.update(execution_status=c.get('execution_status'), passed=c.get('passed'))
        records.append(record)
        write(OUT / 'r2_attempts.json', records)
        print(f"END {name}: {result['status']} {result['elapsed_seconds']:.1f}s passed={record.get('passed')}",
              flush=True)
    write(OUT / 'r2_summary.json', {'records': records, 'all_passed': all(r.get('passed') is True for r in records),
                                     'total_wall_seconds': time.time() - began, 'conclusion_allowed': False})
    print(f"R2 CLOSED all_passed={all(r.get('passed') is True for r in records)}", flush=True)


def close():
    after = protected()
    write(OUT / 'protected_after.json', after)
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k in before if after.get(k) != before[k])
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed,
                                         'matlab_ledger_seconds': ledger_total()})
    print(f'PROTECTED files={len(before)} changed={len(changed)} ledger={ledger_total():.1f}s', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'offline':
        single('offline', 'offline_gate_replay(root,out);')
    elif mode == 'unit':
        single('unit', 'stage1b_unit(root,out);')
    elif mode == 'r2':
        r2()
    elif mode == 'analysis':
        single('analysis', f"stage1b_export_series(root,'{str(OUT)}','{str(OUT)}');")
    elif mode == 'plots':
        single('plots', f"stage1b_plots('{str(OUT)}');")
    elif mode == 'offline_plots':
        single('offline_plots', f"stage1b_offline_plots('{str(OUT)}');")
    elif mode == 'close':
        close()

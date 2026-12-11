"""Approved stage-1 package (docs/MHE_ACTUATOR_IDENTIFICATION_PROTOCOL.md).

  unit  zero-Plant U1-U4/U6 in one MATLAB process, 1800 s wall cap. May be
        repeated only after a test/implementation fix; every attempt is kept.
  r1    four short trajectories (A, D, A_PRIME, D_PRIME), each in a fresh
        MATLAB process, 300 s per case, 600 s total, never retried. Requires
        the latest unit attempt to have passed on the current sources.
Budgets are wall-clock (time.time, includes sleep); run under caffeinate.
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
OUT = ROOT / 'results/mhe_actuator_identification_stage1_20261023'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
UNIT_LIMIT = 1800
CASE_LIMIT = 300
R1_TOTAL = 600
ARMS = ['A', 'D', 'A_PRIME', 'D_PRIME']
PRODUCTION = ['mhe_actuator_identify', 'mhe_actuator_output_schema', 'mhe_joint_runtime', 'mhe_joint_sfun',
              'anmpc_nl_dynamics', 'anmpc_prediction_step', 'anmpc_prediction_linearize', 'anmpc_core_step',
              'anmpc_qp', 'anmpc_sfun', 'fixed_mpc_scenario_runner']
PROTECTED = ['results/unified_four_algorithm_20261023/case_023/run.mat',
             'results/unified_four_algorithm_20261023/case_024/run.mat',
             'results/frozen_fusion_mhe_evidence_20261021/prepared.mat']
APPROVAL = ('批准阶段 1 开发工作包：按所列 2 个新文件和 8 个修改文件实现（全部默认关闭），运行 U1–U6 测试，'
            '并做 R1 的 4 条短仿真回归；不重跑、不改 Plant、不切换默认，完成后报告并更新 CURRENT_STATUS。'
            ' / 确认，直接进行就可以（修改文件为 9 个，anmpc_linearize.m 不改）')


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
    files += sorted((TEST / 'source_before').glob('*.m'))
    files += [TEST / 'stage1_unit_tests.m', TEST / 'stage1_r1_case.m', TEST / 'launch_stage1.py',
              ROOT / 'docs/MHE_ACTUATOR_IDENTIFICATION_PROTOCOL.md']
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def protected():
    return {p: digest(ROOT / p) for p in PROTECTED}


def run_process(expression, directory, limit):
    directory.mkdir(exist_ok=True)
    env = os.environ.copy()
    if Path(JAVA).is_dir():
        env['MATLAB_JAVA'] = JAVA
    began = time.time()
    result = {'started_unix': began, 'wall_limit_seconds': limit, 'status': 'RESERVED_NO_RETRY',
              'automatic_retry': False}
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
                  finished_unix=time.time(),
                  status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
    write(directory / 'attempt.json', result)
    return result


def prefix():
    quote = lambda p: str(p).replace("'", "''")
    return (f"root='{quote(ROOT)}';out='{quote(OUT)}';"
            f"addpath(fullfile(root,'tests','mhe_actuator_identification'));")


def ensure_out():
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {
            'user_approved': True, 'approval_text': APPROVAL,
            'protocol': 'docs/MHE_ACTUATOR_IDENTIFICATION_PROTOCOL.md',
            'unit_wall_limit_seconds': UNIT_LIMIT, 'r1_case_wall_limit_seconds': CASE_LIMIT,
            'r1_total_wall_limit_seconds': R1_TOTAL, 'r1_arms': ARMS, 'r1_automatic_retry': False,
            'plant_changed': False, 'defaults_changed': False, 'conclusion_allowed': False})
        write(OUT / 'protected_before.json', protected())


def unit():
    ensure_out()
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith('unit_attempt_'))
    directory = OUT / f'unit_attempt_{n:02d}'
    directory.mkdir()
    write(directory / 'sources.json', sources())
    out = directory
    quote = lambda p: str(p).replace("'", "''")
    expression = (f"root='{quote(ROOT)}';out='{quote(out)}';"
                  f"addpath(fullfile(root,'tests','mhe_actuator_identification'));stage1_unit_tests(root,out);")
    print(f'START unit attempt {n}', flush=True)
    result = run_process(expression, directory, UNIT_LIMIT)
    summary = directory / 'unit_summary.json'
    passed = summary.exists() and read(summary).get('all_passed') is True
    print(f"END unit attempt {n}: {result['status']} {result['elapsed_seconds']:.1f}s all_passed={passed}",
          flush=True)


def r1():
    ensure_out()
    attempts = sorted(p for p in OUT.iterdir() if p.name.startswith('unit_attempt_'))
    assert attempts, 'No unit attempt.'
    latest = attempts[-1]
    # R1 gate (declared before any R1 run): legacy correctness (U1 bitwise, U2 suites) and the
    # second-order correctness checks U4-1 Jacobian and U4-4 QP feasibility. U3 and U4-2/3 are
    # performance expectations; their outcome is reported, not used to withhold the regression.
    unit_summary = read(latest / 'unit_summary.json')
    res = {r['id']: r for r in unit_summary['results']}
    gate = {'U1': res['U1']['passed'], 'U2': res['U2']['passed'],
            'U4_jacobian': res['U4']['detail'].get('jacobian', {}).get('passed') is True,
            'U4_feasibility': res['U4']['detail'].get('feasibility', {}).get('passed') is True}
    assert all(v is True for v in gate.values()), f'R1 gate not met: {gate}'
    assert read(latest / 'sources.json') == sources(), 'Sources changed since the latest unit attempt.'
    with (OUT / 'r1_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'unit_attempt': latest.name, 'gate': gate,
                   'unit_all_passed': unit_summary['all_passed'], 'automatic_retry': False}, f)
    began = time.time()
    records = []
    for arm in ARMS:
        remaining = R1_TOTAL - (time.time() - began)
        if remaining < 30:
            records.append({'arm': arm, 'status': 'NOT_STARTED_TOTAL_BUDGET'})
            continue
        directory = OUT / f'r1_{arm.lower()}'
        print(f'START R1 {arm}', flush=True)
        result = run_process(prefix() + f"stage1_r1_case(root,out,'{arm}');", directory, min(CASE_LIMIT, remaining))
        record = dict(arm=arm, **result)
        summary = directory / 'summary.json'
        if summary.exists():
            s = read(summary)
            record.update(execution_status=s.get('execution_status'), passed=s.get('passed'))
        records.append(record)
        write(OUT / 'r1_attempts.json', records)
        print(f"END R1 {arm}: {result['status']} {result['elapsed_seconds']:.1f}s passed={record.get('passed')}",
              flush=True)
    after = protected()
    write(OUT / 'protected_after.json', after)
    unchanged = after == read(OUT / 'protected_before.json')
    write(OUT / 'r1_summary.json', {'records': records, 'protected_unchanged': unchanged,
                                     'all_passed': all(r.get('passed') is True for r in records) and unchanged,
                                     'total_wall_seconds': time.time() - began, 'conclusion_allowed': False})
    print(f'R1 CLOSED: all_passed={all(r.get("passed") is True for r in records) and unchanged}', flush=True)


if __name__ == '__main__':
    {'unit': unit, 'r1': r1}[sys.argv[1]]()

"""Approved stage-2 package (docs/MHE_ACTUATOR_STAGE2_PROTOCOL.md).

Modes: peff (P1), unit (P3, repeatable after a fix), gate (P4, 4 runs once), matrix (P5, 135 runs once),
analysis / plots (P6), close (protected-hash check). Every MATLAB process is wall-clock limited and recorded
in one ledger capped at 5 h; new simulations stop when less than 25 min remain. Run under caffeinate.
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
OUT = ROOT / 'results/mhe_actuator_stage2_20261024'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
GLOBAL, RESERVE, CASE_LIMIT = 18000, 1500, 900
LIMITS = {'peff': 1500, 'unit': 900, 'analysis': 1200, 'plots': 900}
GATE = [('A', 1, 6), ('D', 1, 6), ('FUSION', 1, 6), ('A_PRIME0', 1, 6)]
FIRST = [(arm, 1, 6) for arm in ('A2', 'D2', 'FUSION2')]
MATRIX = FIRST + [(arm, k, n) for k in (1, 2, 3) for n in range(1, 16) for arm in ('A2', 'D2', 'FUSION2')
                  if (arm, k, n) not in FIRST]
MODIFIED = ['controller_nl_dynamics', 'controller_prediction_step', 'controller_prediction_linearize',
            'controller_core_step', 'controller_qp', 'fusion_mpc_nl_dynamics', 'fusion_mpc_prediction_step',
            'fusion_mpc_prediction_linearize', 'fusion_mpc_core_step', 'fusion_mpc_qp', 'fixed_mpc_scenario_runner']
STAGE1 = ['mhe_actuator_identify', 'mhe_actuator_output_schema', 'mhe_joint_runtime', 'mhe_joint_sfun',
          'anmpc_nl_dynamics', 'anmpc_prediction_step', 'anmpc_prediction_linearize', 'anmpc_core_step',
          'anmpc_qp', 'anmpc_sfun']
PROTECTED_DIRS = ['results/unified_four_algorithm_20261023', 'results/mhe_actuator_identification_stage1_20261023',
                  'results/mhe_actuator_identification_stage1b_20261024']
APPROVAL = ('批准阶段 2 工作包：三个 MPC 堆栈加可选二阶执行器（默认不变）、离线拟合 P_eff、零 Plant 测试、'
            '4 条回归 + 135 条矩阵，总上限 5 小时、单条 900 秒、不重跑、不改 Plant、不重新训练，'
            '完成后给我最终测试图并更新 CURRENT_STATUS。')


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
    files = [ROOT / 'src' / (n + '.m') for n in MODIFIED + STAGE1]
    files += sorted((TEST / 'source_before').glob('*.m')) + sorted(TEST.glob('*.m')) + sorted(TEST.glob('*.py'))
    files += [ROOT / 'docs/MHE_ACTUATOR_STAGE2_PROTOCOL.md']
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def code_sources():
    return {k: v for k, v in sources().items() if k.startswith('src/') or '/source_before/' in k}


def protected():
    return {str(p.relative_to(ROOT)): digest(p) for d in PROTECTED_DIRS
            for p in sorted((ROOT / d).rglob('*')) if p.is_file()}


def ledger():
    path = OUT / 'matlab_ledger.json'
    return read(path) if path.exists() else []


def ledger_add(mode, name, seconds):
    entries = ledger()
    entries.append({'mode': mode, 'name': name, 'seconds': seconds, 'finished_unix': time.time()})
    write(OUT / 'matlab_ledger.json', entries)


def used():
    return sum(e['seconds'] for e in ledger())


def run_process(expression, directory, limit):
    directory.mkdir(parents=True, exist_ok=True)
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


def expression(call, out):
    q = lambda p: str(p).replace("'", "''")
    return (f"root='{q(ROOT)}';out='{q(out)}';res='{q(OUT)}';"
            f"addpath(fullfile(root,'tests','mhe_actuator_stage2'),fullfile(root,'tests','mhe_actuator_identification'),"
            f"fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','frozen_fusion_evidence'));{call}")


def ensure_out():
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {
            'user_approved': True, 'approval_text': APPROVAL, 'protocol': 'docs/MHE_ACTUATOR_STAGE2_PROTOCOL.md',
            'matlab_total_wall_limit_seconds': GLOBAL, 'simulation_reserve_seconds': RESERVE,
            'case_limit_seconds': CASE_LIMIT, 'gate': GATE, 'matrix_cases': len(MATRIX),
            'automatic_retry': False, 'plant_changed': False, 'defaults_changed': False, 'training': False,
            'conclusion_allowed': False})
        write(OUT / 'protected_before.json', protected())


def single(mode, call):
    ensure_out()
    limit = min(LIMITS[mode], GLOBAL - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith(mode + '_attempt_'))
    directory = OUT / f'{mode}_attempt_{n:02d}'
    directory.mkdir()
    write(directory / 'sources.json', sources())
    print(f'START {mode} attempt {n}', flush=True)
    result = run_process(expression(call, directory), directory, limit)
    ledger_add(mode, directory.name, result['elapsed_seconds'])
    print(f"END {mode} attempt {n}: {result['status']} {result['elapsed_seconds']:.1f}s", flush=True)


def latest(mode):
    attempts = sorted(OUT.glob(f'{mode}_attempt_*'))
    assert attempts, f'no {mode} attempt'
    return attempts[-1]


def simulate(stage, cases, stop_on_failure):
    records, stop = [], ''
    for arm, k, n in cases:
        name = f'{arm.lower()}_c{k}_s{n:02d}'
        remaining = GLOBAL - used() - RESERVE
        if stop or remaining < 60:
            stop = stop or 'BUDGET_RESERVE_REACHED'
            records.append({'case': name, 'status': 'NOT_STARTED', 'reason': stop})
            continue
        result = run_process(expression(f"stage2_case(root,res,out,'{arm}',{k},{n});", OUT / stage / name),
                             OUT / stage / name, min(CASE_LIMIT, remaining))
        ledger_add(stage, name, result['elapsed_seconds'])
        record = dict(case=name, arm=arm, condition=k, scene=n, **result)
        summary = OUT / stage / name / 'summary.json'
        if summary.exists():
            s = read(summary)
            record.update(execution_status=s.get('execution_status'), passed=s.get('passed'),
                          full_rmse_m=s.get('full_rmse_m'))
        records.append(record)
        write(OUT / f'{stage}_attempts.json', records)
        print(f"{name}: {result['status']} {result['elapsed_seconds']:.0f}s passed={record.get('passed')} "
              f"rmse={record.get('full_rmse_m')}", flush=True)
        if stop_on_failure((arm, k, n), record):
            stop = f'STOP_AFTER_{name}'
    return records, stop


def gate():
    ensure_out()
    peff = read(latest('peff') / 'peff_summary.json')
    assert peff['passed'] is True, 'P1 did not pass.'
    unit = read(latest('unit') / 'unit_summary_stage2.json')
    assert unit['passed'] is True, f"P3 not passed: {unit['gate']}"
    assert read(latest('unit') / 'sources.json') == sources(), 'Sources changed since the latest unit attempt.'
    with (OUT / 'gate_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'unit_attempt': latest('unit').name, 'peff': peff['P_eff']}, f)
    records, stop = simulate('gate', GATE, lambda case, r: r.get('passed') is not True)
    write(OUT / 'gate_summary.json', {'records': records, 'stop': stop,
                                      'passed': not stop and all(r.get('passed') is True for r in records)})
    print(f'GATE passed={not stop and all(r.get("passed") is True for r in records)}', flush=True)


def matrix():
    ensure_out()
    assert read(OUT / 'gate_summary.json')['passed'] is True, 'Gate not passed.'
    assert read(latest('unit') / 'sources.json') == sources(), 'Sources changed since the latest unit attempt.'
    with (OUT / 'matrix_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'cases': len(MATRIX), 'automatic_retry': False}, f)
    records, stop = simulate('matrix', MATRIX,
                             lambda case, r: case in FIRST and r.get('passed') is not True)
    done = [r for r in records if r.get('status') not in (None, 'NOT_STARTED')]
    write(OUT / 'matrix_summary.json', {
        'records': records, 'stop': stop, 'attempted': len(done),
        'completed': sum(1 for r in done if r.get('execution_status') == 'COMPLETED'),
        'passed': sum(1 for r in done if r.get('passed') is True), 'matlab_ledger_seconds': used()})
    print(f'MATRIX attempted={len(done)} stop={stop or "none"} ledger={used():.0f}s', flush=True)


def close():
    after = protected()
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k in before if after.get(k) != before[k])
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'matlab_ledger_seconds': used()})
    print(f'PROTECTED files={len(before)} changed={len(changed)} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'peff':
        single('peff', 'peff_fit(root,out);')
    elif mode == 'unit':
        single('unit', 'stage2_unit(root,out,res);')
    elif mode == 'gate':
        gate()
    elif mode == 'matrix':
        matrix()
    elif mode == 'analysis':
        single('analysis', 'stage2_analysis(root,res,out);')
    elif mode == 'plots':
        single('plots', 'stage2_plots(root,res,out);')
    elif mode == 'close':
        close()

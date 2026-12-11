"""Authorized six-case narrow-bound comparison; one launch, no retries, 30 minute cap."""
from pathlib import Path
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
WORKSPACE = ROOT.parent
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/mhe_parameter_bounds_20261023'
PREVIOUS = ROOT / 'results/mhe_parameter_rate_constraint_20261023'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
TOTAL_SECONDS = 1800
AUDIT_RESERVE_SECONDS = 120
NARROW_BOUNDS = [[-0.5, 0.8], [-0.3, 0.8], [-0.8, 0.8], [-0.1, 0.8]]
WIDE_BOUNDS = [[-1.0, 0.8] for _ in range(4)]


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text())


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def check_hashes(items):
    for item in items:
        assert digest(WORKSPACE / item['path']) == item['sha256'], item['path']


def freeze_inputs():
    # Only the explicitly authorized existing scenario entry may differ.
    approved = read(OUT / 'approved_source_before.json')
    approved_by_path = {item['path']: item for item in approved}
    assert set(approved_by_path) == {
        'fresh_path_following/src/fixed_mpc_scenario_runner.m'}
    protected = {item['path']: item for item in read(PREVIOUS / 'protected_after.json')}
    # Prior work added a production helper after the original protected list.
    for item in read(PREVIOUS / 'frozen_sources.json'):
        if item['path'].startswith('fresh_path_following/src/'):
            if item['path'] in protected:
                assert protected[item['path']]['sha256'] == item['sha256'], item['path']
            protected[item['path']] = item
    previous = list(protected.values())
    before = []
    for item in previous:
        actual = digest(WORKSPACE / item['path'])
        if item['path'] in approved_by_path:
            assert approved_by_path[item['path']]['sha256'] == item['sha256'], item['path']
            original = OUT / 'source_before' / Path(item['path']).name
            assert digest(original) == item['sha256'], str(original)
        else:
            assert actual == item['sha256'], item['path']
        before.append({'path': item['path'], 'sha256': actual})
    write(OUT / 'protected_before.json', before)
    old = {item['path']: item for item in read(PREVIOUS / 'old_evidence_before.json')}
    for directory in (PREVIOUS,):
        for item in read(directory / 'seal_manifest.json')['files']:
            path = directory / item['path']
            assert digest(path) == item['sha256'], str(path)
            relative = str(path.relative_to(WORKSPACE))
            old[relative] = {'path': relative, 'sha256': item['sha256']}
        for name in ('seal_manifest.json', 'seal_summary.json'):
            path = directory / name
            relative = str(path.relative_to(WORKSPACE))
            old[relative] = {'path': relative, 'sha256': digest(path)}
    old = list(old.values())
    check_hashes(old)
    write(OUT / 'old_evidence_before.json', old)
    def walk_files(directory):
        for item in directory.iterdir():
            if item.is_dir():
                yield from walk_files(item)
            elif item.suffix in ('.py', '.m'):
                yield item
    sources = sorted(walk_files(TEST))
    sources += [ROOT / 'src' / name for name in (
        'fixed_mpc_scenario_runner.m', 'mhe_joint_config.m', 'mhe_joint_runtime.m',
        'mhe_joint_parameter_bounds.m', 'mhe_joint_apply_parameter_bounds.m',
        'mhe_joint_solve.m', 'mhe_joint_arrival.m')]
    sources += [ROOT / 'docs/MHE_PARAMETER_BOUNDS_PROTOCOL.md',
                ROOT / 'results/fixed_mpc_path_speed_matrix/gentle_20260911_144754_812/report.mat']
    required_tests = {'run_bounds_closed_loop_case.m', 'launch_once.py',
                      'test_parameter_bounds.m', 'audit_saved_results.py'}
    assert required_tests <= {p.name for p in sources}
    snapshot = OUT / 'source_tested'
    snapshot.mkdir()
    frozen = []
    for source in sources:
        destination = snapshot / source.relative_to(ROOT)
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, destination)
        frozen.append({'path': str(source.relative_to(WORKSPACE)), 'sha256': digest(source)})
    write(OUT / 'frozen_sources.json', frozen)
    shutil.copyfile(ROOT / 'docs/CURRENT_STATUS.md', OUT / 'CURRENT_STATUS_before.md')
    return before, old, frozen


def run_process(expression, directory, env, limit, monotonic_start):
    began = time.monotonic()
    result = {'started_unix': time.time(), 'wall_limit_seconds': limit,
              'status': 'RESERVED_NO_RETRY', 'automatic_retry': False}
    write(directory / 'attempt.json', result)
    timed_out = False
    try:
        with (directory / 'console.log').open('wb') as log:
            proc = subprocess.Popen([MATLAB, '-batch', expression], stdout=log,
                stderr=subprocess.STDOUT, env=env, start_new_session=True)
            while proc.poll() is None:
                if time.monotonic() - began >= limit - 3 or time.monotonic() - monotonic_start >= TOTAL_SECONDS - 5:
                    timed_out = True
                    os.killpg(proc.pid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                    break
                time.sleep(0.1)
        result.update(exit_code=proc.returncode, timed_out=timed_out,
            status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
    except Exception as error:
        result.update(exit_code=None, timed_out=timed_out,
                      status='PROCESS_LAUNCH_FAILURE', error=repr(error))
    result.update(elapsed_seconds=time.monotonic()-began, finished_unix=time.time())
    write(directory / 'attempt.json', result)
    return result


def main():
    OUT.mkdir(exist_ok=True)
    # Even an unsuccessful launch consumes this one launch authorization.
    with (OUT / 'launch_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'automatic_retry': False}, f)
    before, old, frozen = freeze_inputs()
    manifest = []
    for payload in (0, 300):
        for arm in ('JOINT', 'STATE_MARGINAL', 'NARROW_BOUNDS'):
            manifest.append({'case_id': len(manifest) + 1, 'speed_m_s': 2.0,
                'payload_kg': payload, 'arm': arm, 'duration_s': 64,
                'seed': 2026082501, 'initial_s_m': 2, 'initial_ey_m': 0.4,
                'initial_epsi_rad': 0, 'max_wall_seconds': 300,
                'parameter_rate_limit_per_s': [],
                'parameter_bounds': NARROW_BOUNDS if arm == 'NARROW_BOUNDS' else WIDE_BOUNDS})
    write(OUT / 'manifest.json', manifest)
    write(OUT / 'authorization.json', {'user_approved': True, 'max_attempts': 6,
        'max_wall_seconds': TOTAL_SECONDS, 'max_case_wall_seconds': 300,
        'max_preflight_wall_seconds': 120, 'automatic_retry': False,
        'fixed_narrow_parameter_bounds': NARROW_BOUNDS,
        'parameter_rate_constraint_enabled': False, 'parameter_sweep': False,
        'default_switch': False, 'training': False, 'conclusion_allowed': False,
        'scope': 'Three MHE-MPC variants x two loads, all at 2 m/s; one zero-optimization preflight'})
    env = os.environ.copy()
    env['MATLAB_JAVA'] = JAVA
    assert Path(JAVA).is_dir() and Path(MATLAB).is_file()
    quote = lambda path: str(path).replace("'", "''")
    prefix = "root='" + quote(ROOT) + "';out='" + quote(OUT) + "';addpath(fullfile(root,'tests','mhe_parameter_bounds'));"
    preflight_dir = OUT / 'preflight'
    preflight_dir.mkdir()
    attempts = []
    write(OUT / 'attempts.json', attempts)
    started = time.time()
    monotonic_start = time.monotonic()
    deadline = started + TOTAL_SECONDS
    write(OUT / 'launch.json', {'start_unix': started, 'deadline_unix': deadline,
        'total_seconds': TOTAL_SECONDS, 'audit_reserve_seconds': AUDIT_RESERVE_SECONDS,
        'clock_starts_before': 'FIRST_CLEAN_MATLAB_PREFLIGHT_PROCESS', 'automatic_retry': False})
    print('START preflight: no optimizations; global budget 1800 seconds', flush=True)
    preflight = run_process(prefix + 'test_parameter_bounds(root,out);',
                            preflight_dir, env, 120, monotonic_start)
    preflight_path = preflight_dir / 'summary.json'
    preflight_ok = (preflight['status'] == 'RETURNED' and preflight_path.is_file())
    if preflight_ok:
        check = read(preflight_path)
        preflight_ok = check.get('passed') is True and check.get('optimization_calls') == 0
    stop_reason = 'ALL_DECLARED_CASES_ATTEMPTED' if preflight_ok else 'PREFLIGHT_FAILURE_NO_RETRY'
    print('END preflight:', 'PASSED' if preflight_ok else 'FAILED', flush=True)
    if preflight_ok:
        for entry in manifest:
            remaining = TOTAL_SECONDS - (time.monotonic() - monotonic_start)
            if remaining <= AUDIT_RESERVE_SECONDS + 15:
                stop_reason = 'GLOBAL_BUDGET_RESERVE_REACHED'
                break
            check_hashes(frozen)
            case_id = entry['case_id']
            case_dir = OUT / f'case_{case_id:02d}'
            case_dir.mkdir()
            limit = min(300, remaining - AUDIT_RESERVE_SECONDS)
            attempt = dict(entry, started_unix=time.time(), wall_limit_seconds=limit,
                           status='RESERVED_NO_RETRY', automatic_retry=False)
            attempts.append(attempt)
            write(OUT / 'attempts.json', attempts)
            print(f"START {case_id}/6 {entry['arm']} payload={entry['payload_kg']}kg remaining={remaining:.1f}s", flush=True)
            result = run_process(prefix + f'run_bounds_closed_loop_case(root,out,{case_id});',
                                 case_dir, env, limit, monotonic_start)
            attempt.update(result)
            write(case_dir / 'attempt.json', attempt)
            write(OUT / 'attempts.json', attempts)
            print(f"END {case_id}/6 status={attempt['status']} elapsed={attempt['elapsed_seconds']:.1f}s", flush=True)
            if attempt['status'] != 'RETURNED':
                stop_reason = 'CASE_' + attempt['status'] + '_NO_RETRY'
                break
            summary_path = case_dir / 'summary.json'
            if not summary_path.is_file():
                stop_reason = 'MISSING_CASE_RECORD_NO_RETRY'
                break
            summary = read(summary_path)
            if summary['execution_status'] != 'COMPLETED' or summary['analysis_status'] != 'COMPLETED':
                stop_reason = 'CASE_EXECUTION_OR_ANALYSIS_FAILURE_NO_RETRY'
                break
            if summary['outcome_status'] != 'SUCCESS' or not summary['performance_comparison_eligible']:
                stop_reason = 'CLOSED_LOOP_OUTCOME_FAILURE_NO_RETRY'
                break
    check_hashes(before)
    check_hashes(frozen)
    check_hashes(old)
    write(OUT / 'protected_after.json', before)
    write(OUT / 'numerical_work_closed.json', {'stop_reason': stop_reason,
        'attempts': len(attempts), 'maximum_attempts': 6, 'preflight_passed': preflight_ok,
        'elapsed_seconds': time.monotonic()-monotonic_start,
        'closed_unix': time.time(), 'deadline_unix': deadline,
        'new_trajectories_authorized': False, 'automatic_retry': False,
        'protected_files_unchanged': len(before), 'old_evidence_files_unchanged': len(old)})
    print('NUMERICAL WORK CLOSED:', stop_reason, flush=True)
    remaining = max(0, TOTAL_SECONDS-(time.monotonic()-monotonic_start))
    if remaining > 1:
        try:
            with (OUT / 'audit_console.log').open('wb') as log:
                audit = subprocess.run([sys.executable, '-B', str(TEST / 'audit_saved_results.py')],
                    stdout=log, stderr=subprocess.STDOUT, env=env, timeout=remaining)
            write(OUT / 'audit_process_exit.json', {'exit_code': audit.returncode, 'time_unix': time.time()})
            print('SAVED-ARRAY AUDIT EXIT:', audit.returncode, flush=True)
        except subprocess.TimeoutExpired:
            write(OUT / 'audit_process_exit.json', {'status': 'GLOBAL_BUDGET_TIMEOUT',
                'time_unix': time.time(), 'automatic_retry': False})
    else:
        write(OUT / 'audit_process_exit.json', {'status': 'BUDGET_EXHAUSTED_NOT_STARTED',
            'time_unix': time.time(), 'automatic_retry': False})


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        if OUT.is_dir():
            write(OUT / 'launcher_failure.json', {'error': repr(error),
                'time_unix': time.time(), 'automatic_retry': False})
        raise

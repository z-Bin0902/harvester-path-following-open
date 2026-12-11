"""Authorized MHE input-semantics package: zero-optimization preflight, offline
replay of saved logs (legacy arm must reproduce the records), then 12 closed-loop
cases. One launch, no automatic retry, 75 minute global cap."""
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
OUT = ROOT / 'results/mhe_input_curvature_repair_20261023'
PREVIOUS = ROOT / 'results/mhe_time_varying_load_20261023'
BASELINE = ROOT / 'results/mhe_prior_closed_loop_20261023'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
TOTAL_SECONDS = 4500
MAX_REPLAY_OPTIMIZATIONS = 3000
APPROVED_CHANGED = ['mhe_joint_model.m', 'mhe_joint_interval_input.m', 'mhe_joint_runtime.m',
                    'mhe_joint_solve.m', 'fixed_mpc_scenario_runner.m']
NEW_SOURCES = ['mhe_joint_curvature_mode.m', 'mhe_joint_kappa_stage.m']


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(Path(path).read_text())


def write(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def check_hashes(items):
    for item in items:
        assert digest(WORKSPACE / item['path']) == item['sha256'], item['path']


def freeze_inputs():
    approved = {'fresh_path_following/src/' + n for n in APPROVED_CHANGED}
    protected = {item['path']: item for item in read(PREVIOUS / 'protected_after.json')}
    for item in read(PREVIOUS / 'frozen_sources.json'):
        if item['path'].startswith('fresh_path_following/src/'):
            protected.setdefault(item['path'], item)
    for name in NEW_SOURCES:
        assert 'fresh_path_following/src/' + name not in protected, name
    before = []
    for path, item in sorted(protected.items()):
        actual = digest(WORKSPACE / path)
        if path in approved:
            snapshot = OUT / 'source_before' / Path(path).name
            assert digest(snapshot) == item['sha256'], 'baseline snapshot mismatch: ' + path
            assert actual != item['sha256'], 'approved change missing: ' + path
        else:
            assert actual == item['sha256'], path
        before.append({'path': path, 'sha256': actual, 'previous_sha256': item['sha256'],
                       'approved_change': path in approved})
    write(OUT / 'protected_before.json', before)
    old = {item['path']: item for item in read(PREVIOUS / 'old_evidence_before.json')}
    for item in read(PREVIOUS / 'seal_manifest.json')['files']:
        path = PREVIOUS / item['path']
        assert digest(path) == item['sha256'], str(path)
        relative = str(path.relative_to(WORKSPACE))
        old[relative] = {'path': relative, 'sha256': item['sha256']}
    for case in BASELINE.glob('case_*/run.mat'):
        relative = str(case.relative_to(WORKSPACE))
        old.setdefault(relative, {'path': relative, 'sha256': digest(case)})
    old = list(old.values())
    check_hashes(old)
    write(OUT / 'old_evidence_before.json', old)
    sources = sorted(p for p in TEST.iterdir() if p.suffix in ('.py', '.m'))
    sources += [ROOT / 'src' / n for n in APPROVED_CHANGED + NEW_SOURCES]
    sources += [ROOT / 'src' / n for n in ('mhe_joint_config.m', 'mhe_joint_arrival.m',
                'mhe_joint_parameter_bounds.m', 'mhe_joint_apply_parameter_bounds.m',
                'anmpc_sfun.m', 'anmpc_parameter_input.m', 'reference_path_eval.m')]
    sources += [ROOT / 'docs/MHE_INPUT_CURVATURE_REPAIR_PROTOCOL.md',
                ROOT / 'results/fixed_mpc_path_speed_matrix/gentle_20260911_144754_812/report.mat']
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
    directory.mkdir(exist_ok=True)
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
                if (time.monotonic() - began >= limit - 3 or
                        time.monotonic() - monotonic_start >= TOTAL_SECONDS - 5):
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
                      status='TIMEOUT' if timed_out else
                      ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
    except Exception as error:
        result.update(exit_code=None, timed_out=timed_out,
                      status='PROCESS_LAUNCH_FAILURE', error=repr(error))
    result.update(elapsed_seconds=time.monotonic() - began, finished_unix=time.time())
    write(directory / 'attempt.json', result)
    return result


def main():
    assert OUT.is_dir() and (OUT / 'source_before').is_dir()
    with (OUT / 'launch_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'automatic_retry': False}, f)
    before, old, frozen = freeze_inputs()
    manifest = []
    for speed, duration in ((0.8, 114), (1.25, 84), (2.0, 64)):
        for payload in (0, 300):
            for arm in ('INPUT_FIX_FULL', 'INPUT_FIX_PARAMS_ONLY'):
                manifest.append({'case_id': len(manifest) + 1, 'speed_m_s': speed,
                                 'payload_kg': payload, 'arm': arm, 'duration_s': duration,
                                 'seed': 2026082501, 'initial_s_m': 2, 'initial_ey_m': 0.4,
                                 'initial_epsi_rad': 0, 'max_wall_seconds': 300,
                                 'input_reconstruction': 'linear_measured',
                                 'curvature_reconstruction': 'path_station',
                                 'published_state': 'estimate' if arm == 'INPUT_FIX_FULL' else 'measurement'})
    write(OUT / 'manifest.json', manifest)
    write(OUT / 'authorization.json', {
        'user_approved': True, 'approval_text': '批准执行', 'max_closed_loop_attempts': 12,
        'max_replay_optimizations': MAX_REPLAY_OPTIMIZATIONS, 'max_wall_seconds': TOTAL_SECONDS,
        'max_case_wall_seconds': 300, 'automatic_retry': False, 'default_switch': False,
        'weights_prior_bounds_mpc_changed': False, 'training': False, 'paper_changed': False,
        'conclusion_allowed': False,
        'scope': 'Opt-in MHE input semantics (linear measured delta/vx + path-station curvature); '
                 'zero-optimization preflight; offline replay of saved logs; 12 closed-loop cases'})
    env = os.environ.copy()
    java_used = Path(JAVA).is_dir()
    if java_used:
        env['MATLAB_JAVA'] = JAVA
    assert Path(MATLAB).is_file()
    quote = lambda path: str(path).replace("'", "''")
    prefix = ("root='" + quote(ROOT) + "';out='" + quote(OUT) +
              "';addpath(fullfile(root,'tests','mhe_input_curvature_repair'));")
    started = time.time()
    monotonic_start = time.monotonic()
    deadline = started + TOTAL_SECONDS
    write(OUT / 'launch.json', {'start_unix': started, 'deadline_unix': deadline,
                                'total_seconds': TOTAL_SECONDS, 'matlab_java_override': java_used,
                                'automatic_retry': False})
    stop_reason = 'ALL_DECLARED_WORK_ATTEMPTED'
    print('START preflight (no optimizations)', flush=True)
    pre = run_process(prefix + 'preflight_input_curvature(root,out);', OUT / 'preflight',
                      env, 180, monotonic_start)
    ok = pre['status'] == 'RETURNED' and (OUT / 'preflight/summary.json').is_file()
    if ok:
        check = read(OUT / 'preflight/summary.json')
        ok = check.get('passed') is True and check.get('optimization_calls') == 0
    print('END preflight:', 'PASSED' if ok else 'FAILED', flush=True)
    if not ok:
        stop_reason = 'PREFLIGHT_FAILURE_NO_RETRY'
    replay_ok = False
    if ok:
        remaining = TOTAL_SECONDS - (time.monotonic() - monotonic_start)
        limit = min(2100, remaining - 12 * 120)
        print(f'START offline replay: limit {limit:.0f}s, max {MAX_REPLAY_OPTIMIZATIONS} optimizations', flush=True)
        rep = run_process(prefix + f'replay_saved_logs(root,out,{MAX_REPLAY_OPTIMIZATIONS},'
                          f'{started + (time.monotonic() - monotonic_start) + limit:.3f});',
                          OUT / 'offline_replay', env, limit, monotonic_start)
        path = OUT / 'offline_replay/summary.json'
        replay_ok = rep['status'] == 'RETURNED' and path.is_file() and read(path).get('gate_passed') is True
        print('END offline replay:', 'GATE PASSED' if replay_ok else 'GATE FAILED', flush=True)
        if not replay_ok:
            stop_reason = 'REPLAY_GATE_FAILURE_NO_RETRY'
    attempts = []
    if replay_ok:
        for entry in manifest:
            remaining = TOTAL_SECONDS - (time.monotonic() - monotonic_start)
            if remaining <= 60:
                stop_reason = 'GLOBAL_BUDGET_RESERVE_REACHED'
                break
            check_hashes(frozen)
            case_id = entry['case_id']
            case_dir = OUT / f'case_{case_id:02d}'
            limit = min(300, remaining - 30)
            attempt = dict(entry, started_unix=time.time(), wall_limit_seconds=limit,
                           status='RESERVED_NO_RETRY', automatic_retry=False)
            attempts.append(attempt)
            write(OUT / 'attempts.json', attempts)
            print(f"START {case_id}/12 {entry['arm']} {entry['speed_m_s']}m/s "
                  f"payload={entry['payload_kg']}kg remaining={remaining:.0f}s", flush=True)
            result = run_process(prefix + f'run_input_curvature_case(root,out,{case_id});',
                                 case_dir, env, limit, monotonic_start)
            attempt.update(result)
            write(case_dir / 'attempt.json', attempt)
            write(OUT / 'attempts.json', attempts)
            print(f"END {case_id}/12 status={attempt['status']} elapsed={attempt['elapsed_seconds']:.1f}s",
                  flush=True)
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
    check_hashes(before)
    check_hashes(frozen)
    check_hashes(old)
    write(OUT / 'protected_after.json', before)
    write(OUT / 'numerical_work_closed.json', {
        'stop_reason': stop_reason, 'preflight_passed': ok, 'replay_gate_passed': replay_ok,
        'closed_loop_attempts': len(attempts), 'maximum_closed_loop_attempts': 12,
        'elapsed_seconds': time.monotonic() - monotonic_start, 'closed_unix': time.time(),
        'deadline_unix': deadline, 'automatic_retry': False,
        'protected_files_checked': len(before), 'old_evidence_files_unchanged': len(old)})
    print('NUMERICAL WORK CLOSED:', stop_reason, flush=True)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        if OUT.is_dir():
            write(OUT / 'launcher_failure.json', {'error': repr(error), 'time_unix': time.time(),
                                                  'automatic_retry': False})
        raise

"""Authorized 18-case comparison, one attempt per case, absolute 60 min cap."""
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
OUT = ROOT / 'results/mhe_prior_closed_loop_20261023'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()

def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

def main():
    OUT.mkdir(exist_ok=True)
    # No resume flag exists. An unsuccessful launch also consumes the authorization.
    with (OUT / 'launch_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'automatic_retry': False}, f)
    old_root = ROOT / 'results/mhe_parameter_prior_removal_20261023/authorized_recovery'
    protected = json.loads((old_root / 'protected_before.json').read_text())
    approved_source = 'fresh_path_following/src/fixed_mpc_scenario_runner.m'
    before = []
    for item in protected:
        actual = digest(WORKSPACE / item['path'])
        assert actual == item['sha256'] or item['path'] == approved_source, item['path']
        before.append({'path': item['path'], 'sha256': actual})
    original_runner = OUT / 'source_before/fixed_mpc_scenario_runner.m'
    expected = next(x['sha256'] for x in protected if x['path'] == approved_source)
    assert digest(original_runner) == expected, 'Original runner snapshot mismatch.'
    write(OUT / 'protected_before.json', before)
    old = json.loads((old_root / 'old_evidence_before.json').read_text())
    for item in old:
        assert digest(WORKSPACE / item['path']) == item['sha256'], item['path']
    write(OUT / 'old_evidence_before.json', old)
    sources = list(p for p in TEST.iterdir() if p.suffix in ('.py', '.m'))
    sources += [ROOT / 'src/fixed_mpc_scenario_runner.m', ROOT / 'src/mhe_joint_config.m',
                ROOT / 'src/mhe_joint_solve.m', ROOT / 'docs/MHE_PRIOR_CLOSED_LOOP_PROTOCOL.md',
                ROOT / 'results/fixed_mpc_path_speed_matrix/gentle_20260911_144754_812/report.mat']
    snapshot = OUT / 'source_tested'
    snapshot.mkdir()
    frozen = []
    for source in sources:
        shutil.copyfile(source, snapshot / source.name)
        frozen.append({'path': str(source.relative_to(WORKSPACE)), 'sha256': digest(source)})
    write(OUT / 'frozen_sources.json', frozen)
    shutil.copyfile(ROOT / 'docs/CURRENT_STATUS.md', OUT / 'CURRENT_STATUS_before.md')
    manifest = []
    for speed, duration in ((0.8, 114), (1.25, 84), (2.0, 64)):
        for payload in (0, 300):
            for arm in ('FIXED', 'JOINT', 'STATE_MARGINAL'):
                manifest.append({'case_id': len(manifest) + 1, 'speed_m_s': speed,
                    'payload_kg': payload, 'arm': arm, 'duration_s': duration,
                    'seed': 2026082501, 'initial_s_m': 2, 'initial_ey_m': 0.4,
                    'initial_epsi_rad': 0, 'max_wall_seconds': 300})
    write(OUT / 'manifest.json', manifest)
    write(OUT / 'authorization.json', {'user_approved': True, 'max_attempts': 18,
        'max_wall_seconds': 3600, 'max_case_wall_seconds': 300,
        'automatic_retry': False, 'default_switch': False, 'training': False,
        'conclusion_allowed': False, 'scope': 'Initial closed-loop comparison; 3 arms x 3 speeds x 2 loads'})
    env = os.environ.copy()
    env['MATLAB_JAVA'] = JAVA
    assert Path(JAVA).is_dir() and Path(MATLAB).is_file()
    started = time.time()
    monotonic_start = time.monotonic()
    deadline = started + 3600
    write(OUT / 'launch.json', {'start_unix': started, 'deadline_unix': deadline,
        'total_seconds': 3600, 'audit_reserve_seconds': 120, 'automatic_retry': False})
    attempts = []
    stop_reason = 'ALL_DECLARED_CASES_ATTEMPTED'
    quote = lambda p: str(p).replace("'", "''")
    for entry in manifest:
        remaining = 3600 - (time.monotonic() - monotonic_start)
        if remaining <= 135:
            stop_reason = 'GLOBAL_BUDGET_RESERVE_REACHED'
            break
        for item in frozen:
            assert digest(WORKSPACE / item['path']) == item['sha256'], item['path']
        case_id = entry['case_id']
        case_dir = OUT / f'case_{case_id:02d}'
        case_dir.mkdir()
        limit = min(300, remaining - 120)
        attempt = dict(entry, started_unix=time.time(), wall_limit_seconds=limit,
                       status='RESERVED_NO_RETRY')
        write(case_dir / 'attempt.json', attempt)
        attempts.append(attempt)
        write(OUT / 'attempts.json', attempts)
        expression = "root='" + quote(ROOT) + "';out='" + quote(OUT) + "';addpath(fullfile(root,'tests','mhe_prior_closed_loop'));run_closed_loop_case(root,out," + str(case_id) + ");"
        print(f"START {case_id}/18 {entry['arm']} {entry['speed_m_s']}m/s payload={entry['payload_kg']}kg remaining={remaining:.1f}s", flush=True)
        case_start = time.monotonic()
        timed_out = False
        with (case_dir / 'console.log').open('wb') as log:
            proc = subprocess.Popen([MATLAB, '-batch', expression], stdout=log,
                stderr=subprocess.STDOUT, env=env, start_new_session=True)
            while proc.poll() is None:
                if time.monotonic() - case_start >= limit-3 or time.monotonic() - monotonic_start >= 3595:
                    timed_out = True
                    os.killpg(proc.pid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                    break
                time.sleep(0.1)
        attempt.update(exit_code=proc.returncode, timed_out=timed_out,
            elapsed_seconds=time.monotonic()-case_start, finished_unix=time.time(),
            status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
        write(case_dir / 'attempt.json', attempt)
        write(OUT / 'attempts.json', attempts)
        print(f"END {case_id}/18 status={attempt['status']} elapsed={attempt['elapsed_seconds']:.1f}s", flush=True)
        if timed_out or proc.returncode:
            stop_reason = 'CASE_TIMEOUT_NO_RETRY' if timed_out else 'PROCESS_FAILURE_NO_RETRY'
            break
        summary_path = case_dir / 'summary.json'
        if not summary_path.is_file():
            stop_reason = 'MISSING_CASE_RECORD_NO_RETRY'
            break
        summary = json.loads(summary_path.read_text())
        if summary['execution_status'] != 'COMPLETED' or summary['analysis_status'] != 'COMPLETED':
            stop_reason = 'CASE_EXECUTION_OR_ANALYSIS_FAILURE_NO_RETRY'
            break
    protected_after = []
    for item in before:
        actual = digest(WORKSPACE / item['path'])
        protected_after.append({'path': item['path'], 'sha256': actual})
        assert actual == item['sha256'], item['path']
    write(OUT / 'protected_after.json', protected_after)
    for item in old:
        assert digest(WORKSPACE / item['path']) == item['sha256'], item['path']
    write(OUT / 'numerical_work_closed.json', {'stop_reason': stop_reason,
        'attempts': len(attempts), 'maximum_attempts': 18,
        'elapsed_seconds': time.monotonic()-monotonic_start,
        'closed_unix': time.time(), 'deadline_unix': deadline,
        'new_trajectories_authorized': False, 'automatic_retry': False,
        'protected_files_unchanged': len(before), 'old_evidence_files_unchanged': len(old)})
    print('NUMERICAL WORK CLOSED:', stop_reason, flush=True)
    remaining = max(0, 3600-(time.monotonic()-monotonic_start))
    if remaining > 1:
        with (OUT / 'audit_console.log').open('wb') as log:
            audit = subprocess.run([sys.executable, '-B', str(TEST/'audit_saved_results.py')],
                stdout=log, stderr=subprocess.STDOUT, env=env, timeout=remaining)
        write(OUT / 'audit_process_exit.json', {'exit_code':audit.returncode,'time_unix':time.time()})
        print('SAVED-ARRAY AUDIT EXIT:',audit.returncode,flush=True)

if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        if OUT.is_dir():
            write(OUT / 'launcher_failure.json', {'error': repr(error),
                'time_unix': time.time(), 'automatic_retry': False})
        raise

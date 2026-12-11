"""One authorized launch, fixed budget, no automatic resume or retry."""
from pathlib import Path
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time

root = Path(__file__).resolve().parents[2]
workspace = root.parent
test = Path(__file__).resolve().parent
out = root / 'results/mhe_parameter_prior_removal_20261023'
allowed = {'fresh_path_following/src/mhe_joint_config.m', 'fresh_path_following/src/mhe_joint_solve.m'}

def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()

def write(name, value):
    (out / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

def bounded(command, environment, logname, deadline):
    with (out / logname).open('wb') as log:
        proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                env=environment, start_new_session=True)
        while proc.poll() is None:
            if time.time() >= deadline:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                write('outer_timeout.json', {'deadline_unix': deadline, 'time_unix': time.time()})
                return 124
            time.sleep(0.25)
        return proc.returncode

def main():
    global out
    origin = None
    if len(sys.argv) > 1:
        assert sys.argv[1:] == ['--authorized-recovery'], 'Unknown launch arguments.'
        origin = out
        previous = json.loads((origin / 'budget.json').read_text())
        assert previous['status'] == 'stopped_no_retry' and previous['calls_reserved'] == 0
        assert previous['calls_returned'] == 0
        first = json.loads((origin / 'launch.json').read_text())
        assert time.time() < first['absolute_deadline_unix'], 'Original deadline expired; do not reset.'
        out = origin / 'authorized_recovery'
    out.mkdir(exist_ok=True)
    assert not (out / 'launch.json').exists(), 'Preserve previous attempt; no automatic retry.'
    write('authorization.json', {'user_request': '删掉此前项目治理技能；按照上述候选与36次回归方案实施，并同步论文',
        'authorized': True, 'max_optimization_calls': 36, 'max_seconds': 1800,
        'default_switch': False, 'new_vehicle_trajectories': 0, 'training_updates': 0,
        'automatic_retry': False, 'conclusion_allowed': False})
    if origin is not None:
        write('recovery_authorization.json', {'explicit_recovery_required': True,
            'scope': 'Repair summary-record struct initialization; original 36-call ceiling and absolute deadline unchanged',
            'original_attempt': str(origin), 'original_optimization_calls': 0,
            'original_failure_sha256': digest(origin / 'failure.json'),
            'original_deadline_unix': first['absolute_deadline_unix'],
            'no_numerical_method_or_threshold_change': True})
    protected = json.loads((root / 'results/mhe_full_history_diagnosis_20261022/protected_before.json').read_text())
    current = []
    for record in protected:
        path = workspace / record['path']
        actual = digest(path)
        assert actual == record['sha256'] or record['path'] in allowed, record['path']
        current.append({'path': record['path'], 'sha256': actual})
    write('protected_before.json', current)
    old = json.loads((root / 'results/mhe_full_history_diagnosis_20261022/old_evidence_before.json').read_text())
    for record in old:
        assert digest(workspace / record['path']) == record['sha256'], record['path']
    write('old_evidence_before.json', old)
    sources = [root / 'src/mhe_joint_solve.m', root / 'src/mhe_joint_config.m',
               root / 'tests/mheParameterPriorRemovalTest.m', root / 'docs/MHE_PARAMETER_PRIOR_REMOVAL_PROTOCOL.md']
    sources += sorted(p for p in test.iterdir() if p.is_file() and p.suffix in ('.m', '.py'))
    snapshot = out / 'source_tested'
    snapshot.mkdir(exist_ok=True)
    frozen = []
    for path in sources:
        shutil.copyfile(path, snapshot / path.name)
        frozen.append({'path': str(path.relative_to(workspace)), 'sha256': digest(path)})
    write('frozen_source.json', frozen)
    shutil.copyfile(root / 'docs/CURRENT_STATUS.md', out / 'CURRENT_STATUS_before.md')
    environment = os.environ.copy()
    environment['MATLAB_JAVA'] = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
    assert Path(environment['MATLAB_JAVA']).is_dir()
    start = first['start_unix'] if origin is not None else time.time()
    deadline = first['absolute_deadline_unix'] if origin is not None else start + 1800
    assert time.time() < deadline, 'Original deadline expired; no new launch.'
    write('launch.json', {'start_unix': start, 'absolute_deadline_unix': deadline,
                          'environment': 'outside sandbox', 'automatic_retry': False})
    quote = lambda p: str(p).replace("'", "''")
    expression = "root='" + quote(root) + "';out='" + quote(out) + "';addpath(fullfile(root,'tests','mhe_parameter_prior_removal'));run_parameter_prior_removal_validation(root,out);"
    rc = bounded(['/Applications/MATLAB_R2026b.app/bin/matlab', '-batch', expression], environment, 'console.log', deadline)
    write('process_exit.json', {'exit_code': rc, 'time_unix': time.time()})
    if rc:
        print('Stopped without retry; MATLAB exit:', rc)
        return rc
    rc = bounded([sys.executable, '-B', str(test / 'audit_parameter_prior_removal.py'), str(out)],
                 environment, 'audit_console.log', deadline)
    write('audit_process_exit.json', {'exit_code': rc, 'time_unix': time.time()})
    write('numerical_work_closed.json', {'elapsed_seconds_from_launch': time.time() - start,
        'max_seconds': 1800, 'max_optimization_calls': 36, 'audit_exit': rc,
        'additional_numerical_work_authorized': False})
    print('Validation and audit exit:', rc)
    return rc

if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        if out.is_dir():
            write('launch_failure.json', {'error': repr(error), 'time_unix': time.time(), 'automatic_retry': False})
        raise

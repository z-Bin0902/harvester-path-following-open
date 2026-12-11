"""One approved bounded launch; content-only snapshots, no automatic restart."""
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
test = Path(__file__).resolve().parent
workspace = root.parent
out = root / 'results/mhe_full_history_diagnosis_20261022'

def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda: f.read(1024 * 1024), b''):
            h.update(data)
    return h.hexdigest()

def write(name, value):
    (out / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

def run_bounded(cmd, env, logfile, deadline=None):
    launch = time.time()
    with (out / logfile).open('wb') as f:
        proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        numerical = deadline is not None
        cutoff = deadline if numerical else launch + 180
        while proc.poll() is None:
            if not numerical and (out / 'started.json').exists():
                try:
                    stamp = json.loads((out / 'started.json').read_text())
                except json.JSONDecodeError:
                    stamp = None
                if stamp:
                    cutoff = stamp['start_unix'] + 7200
                    numerical = True
                    write('absolute_deadline.json', {'start_unix': stamp['start_unix'], 'deadline_unix': cutoff})
            if time.time() >= cutoff:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                write('outer_timeout.json', {'deadline_unix': cutoff, 'stopped_unix': time.time(), 'stage': logfile})
                return 124
            time.sleep(.25)
        return proc.returncode

assert not out.exists(), 'One attempt only; preserve earlier results or failure.'
out.mkdir()
(out / 'calls').mkdir()
(out / 'source_tested').mkdir()
write('authorization.json', {
    'user_authorized': True,
    'request': '按上述方案和验收标准执行三项诊断对照，复用现有数据，最多1077次优化、120分钟，严格执行停止门。',
    'max_calls': 1077, 'max_seconds': 7200, 'max_prediction_calls': 216,
    'clock_start': 'First MATLAB numerical preflight', 'automatic_retry': False,
    'automatic_budget_reset': False, 'production_change': False,
    'new_vehicle_trajectories': 0, 'training_updates': 0, 'critic_updates': 0,
})
try:
    older = root / 'results/mhe_parameter_residual_ablation_20261022'
    protected = json.loads((older / 'protected_before.json').read_text())
    for item in protected:
        assert digest(workspace / item['path']) == item['sha256'], item['path']
    write('protected_before.json', protected)
    old_evidence = []
    for name in ('mhe_input_prior_repair_20261021', 'mhe_parameter_residual_ablation_20261022', 'mhe_arrival_relinearization_20261022'):
        folder = root / 'results' / name
        manifest = json.loads((folder / 'seal_manifest.json').read_text())
        for item in manifest['files']:
            p = folder / item['path']
            assert digest(p) == item['sha256'], str(p)
            old_evidence.append({'path': str(p.relative_to(workspace)), 'sha256': item['sha256'], 'bytes': p.stat().st_size})
        for filename in ('seal_manifest.json', 'seal_summary.json'):
            p = folder / filename
            if p.exists():
                old_evidence.append({'path': str(p.relative_to(workspace)), 'sha256': digest(p), 'bytes': p.stat().st_size})
    write('old_evidence_before.json', old_evidence)
    shutil.copyfile(root / 'docs/CURRENT_STATUS.md', out / 'CURRENT_STATUS_before.md')
    sources = sorted(p for p in test.iterdir() if p.is_file())
    sources.append(root / 'docs/MHE_FULL_HISTORY_DIAGNOSIS_PROTOCOL.md')
    frozen = []
    for p in sources:
        shutil.copyfile(p, out / 'source_tested' / p.name)
        frozen.append({'path': str(p.relative_to(workspace)), 'sha256': digest(p), 'bytes': p.stat().st_size})
    write('frozen_source.json', frozen)
    env = os.environ.copy()
    env['MATLAB_JAVA'] = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
    assert Path(env['MATLAB_JAVA']).is_dir()
    cmd = ['/Applications/MATLAB_R2026b.app/bin/matlab', '-batch',
           "root='" + str(root).replace("'", "''") + "';addpath(fullfile(root,'tests','mhe_full_history_diagnosis'));run_full_history_diagnosis(root);"]
    write('launch.json', {'launch_unix': time.time(), 'environment': 'outside sandbox', 'max_startup_seconds': 180})
    rc = run_bounded(cmd, env, 'console.log')
    write('process_exit.json', {'exit_code': rc, 'finished_unix': time.time()})
    if rc != 0:
        print('Stopped without retry; MATLAB return code:', rc)
        sys.exit(rc)
    deadline = json.loads((out / 'started.json').read_text())['start_unix'] + 7200
    audit_cmd = [sys.executable,
                 '-B', str(test / 'audit_saved_results.py')]
    rc = run_bounded(audit_cmd, env, 'audit_console.log', deadline)
    write('audit_process_exit.json', {'exit_code': rc, 'finished_unix': time.time()})
    if rc == 0:
        start = json.loads((out / 'started.json').read_text())['start_unix']
        write('numerical_work_closed.json', {'closed_unix': time.time(), 'elapsed_seconds': time.time()-start,
              'max_seconds': 7200, 'additional_numerical_work_authorized': False})
    print('Diagnostic and audit process return code:', rc)
    sys.exit(rc)
except Exception as exc:
    write('launch_failure.json', {'error': repr(exc), 'time_unix': time.time(), 'automatic_retry': False})
    raise

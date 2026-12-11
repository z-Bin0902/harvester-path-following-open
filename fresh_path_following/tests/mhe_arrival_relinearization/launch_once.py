"""One user-approved 1200-call/60-minute offline run; no recovery or retry."""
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
out = root / 'results/mhe_arrival_relinearization_20261022'
old = root / 'results/mhe_parameter_residual_ablation_20261022'
base = root / 'results/mhe_input_prior_repair_20261021'

def digest(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda: f.read(1024 * 1024), b''):
            h.update(data)
    return h.hexdigest()

def write(name, value):
    (out / name).write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')

assert not out.exists(), 'Only one authorized attempt. Preserve any prior failure.'
out.mkdir()
(out / 'calls').mkdir()
(out / 'source_tested').mkdir()
write('authorization.json', {
    'user_answer': '批准1200次、60分钟离线验证',
    'candidate': 'Relinearize the leaving transition at the preceding usable MHE trajectory; retain affine correction.',
    'max_calls': 1200, 'max_seconds': 3600, 'reused_sequences': 12,
    'clock_start': 'First MATLAB numerical preflight',
    'automatic_retry': False, 'automatic_budget_reset': False,
    'production_change': False, 'new_vehicle_trajectories': 0,
    'training_updates': 0, 'critic_updates': 0,
    'performance_thresholds_unchanged': True,
})
try:
    # Protect all earlier-listed production, policy, checkpoint and paper objects.
    protected = json.loads((old / 'protected_before.json').read_text())
    for item in protected:
        assert digest(workspace / item['path']) == item['sha256'], item['path']
    write('protected_before.json', protected)
    old_evidence = []
    for folder in (base, old):
        manifest = json.loads((folder / 'seal_manifest.json').read_text())
        for item in manifest['files']:
            p = folder / item['path']
            assert digest(p) == item['sha256'], str(p)
            old_evidence.append({'path': str(p.relative_to(workspace)), 'sha256': item['sha256'], 'bytes': p.stat().st_size})
        p = folder / 'seal_manifest.json'
        old_evidence.append({'path': str(p.relative_to(workspace)), 'sha256': digest(p), 'bytes': p.stat().st_size})
    write('old_evidence_before.json', old_evidence)
    shutil.copy2(root / 'docs/CURRENT_STATUS.md', out / 'CURRENT_STATUS_before.md')
    sources = [test / 'mhe_relinearized_arrival.m', test / 'run_arrival_relinearization.m',
               Path(__file__).resolve(), root / 'docs/MHE_ARRIVAL_RELINEARIZATION_PROTOCOL.md']
    frozen = []
    for p in sources:
        shutil.copy2(p, out / 'source_tested' / p.name)
        frozen.append({'path': str(p.relative_to(workspace)), 'sha256': digest(p), 'bytes': p.stat().st_size})
    write('frozen_source.json', frozen)
    env = os.environ.copy()
    env['MATLAB_JAVA'] = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
    assert Path(env['MATLAB_JAVA']).is_dir()
    cmd = ['/Applications/MATLAB_R2026b.app/bin/matlab', '-batch',
           "root='" + str(root).replace("'", "''") + "';addpath(fullfile(root,'tests','mhe_arrival_relinearization'));run_arrival_relinearization(root);"]
    launch_time = time.time()
    write('launch.json', {'launch_unix': launch_time, 'environment': 'outside sandbox', 'max_startup_seconds': 180})
    with (out / 'console.log').open('wb') as f:
        proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        deadline = launch_time + 180
        numerical_started = False
        while proc.poll() is None:
            if not numerical_started and (out / 'started.json').exists():
                try:
                    stamp = json.loads((out / 'started.json').read_text())
                except json.JSONDecodeError:
                    stamp = None
                if stamp is not None:
                    deadline = stamp['start_unix'] + 3600
                    numerical_started = True
                    write('absolute_deadline.json', {'start_unix': stamp['start_unix'], 'deadline_unix': deadline})
            if time.time() >= deadline:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                write('outer_timeout.json', {'deadline_unix': deadline, 'stopped_unix': time.time(), 'numerical_started': numerical_started})
                sys.exit(124)
            time.sleep(.25)
        write('process_exit.json', {'exit_code': proc.returncode, 'finished_unix': time.time()})
        print('Single-candidate process exit:', proc.returncode)
        sys.exit(proc.returncode)
except Exception as exc:
    write('launch_failure.json', {'error': repr(exc), 'time_unix': time.time(), 'automatic_retry': False})
    raise

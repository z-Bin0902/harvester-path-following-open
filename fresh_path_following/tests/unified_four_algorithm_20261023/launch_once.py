"""Approved unified four-algorithm test (A, D, frozen RL, fusion): zero-Plant
preflight, 180 closed loops + 3 equivalence loops in fresh MATLAB processes,
then reproducibility/equivalence post-processing and figures. One launch, no
automatic retry, 18000 s global cap, 900 s per closed loop."""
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
OUT = ROOT / 'results/unified_four_algorithm_20261023'
PREVIOUS = ROOT / 'results/mhe_input_curvature_repair_20261023'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
TOTAL_SECONDS = 18000
CASE_LIMIT = 900
PREFLIGHT_LIMIT = 900
POST_RESERVE = 1500
EQUIVALENCE_SCENES = (2, 6, 12)
REFERENCE_DIRS = [
    'results/frozen_fusion_mhe_evidence_20261021',
    'results/restored_shared_rl_baseline/check_20261020_063423_456',
    'results/plant_mismatch/fixed_parameter_mismatch/payload_1200kg_20260915_181617_848',
    'results/plant_mismatch/time_varying_disturbed_mismatch/payload_ramp_force_1000N_20260917_205346_358',
    'results/rl_td3_preview_training/small_joint_20260914_212745_527',
    'results/fusion_td3_frozen_critic_training/train_20260928_084108_227',
    'results/fixed_mpc_path_speed_matrix/gentle_20260911_144754_812',
]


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


def listing(paths):
    return [{'path': str(Path(p).relative_to(WORKSPACE)), 'sha256': digest(p)} for p in paths]


def check_hashes(items):
    bad = [i['path'] for i in items if digest(WORKSPACE / i['path']) != i['sha256']]
    assert not bad, 'hash changed: ' + ', '.join(bad[:5])


def freeze_inputs():
    protected = read(PREVIOUS / 'protected_after.json')
    current = [{'path': i['path'], 'sha256': digest(WORKSPACE / i['path'])} for i in protected]
    changed = [c['path'] for c, p in zip(current, protected) if c['sha256'] != p['sha256']]
    assert not changed, 'protected objects changed since the previous package: ' + ', '.join(changed[:5])
    write(OUT / 'protected_before.json', current)
    old = {i['path']: i for i in read(PREVIOUS / 'old_evidence_before.json')}
    for p in sorted(PREVIOUS.rglob('*')):
        if p.is_file():
            rel = str(p.relative_to(WORKSPACE))
            old.setdefault(rel, {'path': rel, 'sha256': None})
    old = [{'path': k, 'sha256': digest(WORKSPACE / k)} for k in sorted(old)]
    write(OUT / 'old_evidence_before.json', old)
    references = []
    for d in REFERENCE_DIRS:
        references += [p for p in sorted((ROOT / d).rglob('*')) if p.is_file()]
    references = listing(references)
    write(OUT / 'reference_sources.json', references)
    sources = sorted(p for p in TEST.iterdir() if p.suffix in ('.py', '.m'))
    sources += sorted((ROOT / 'tests/frozen_fusion_evidence').glob('*.m'))
    sources += [ROOT / 'tests/fusionSharedRlInterfaceTest.m',
                ROOT / 'docs/UNIFIED_FOUR_ALGORITHM_TEST_PROTOCOL.md']
    snapshot = OUT / 'source_tested'
    snapshot.mkdir()
    for s in sources:
        target = snapshot / s.relative_to(ROOT)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(s, target)
    frozen = listing(sources)
    write(OUT / 'frozen_sources.json', frozen)
    shutil.copyfile(ROOT / 'docs/CURRENT_STATUS.md', OUT / 'CURRENT_STATUS_before.md')
    return current, old, references, frozen


def build_manifest():
    manifest = []
    names = ['baseline', 'fixed_1200kg', 'ramp_disturbed']
    for k in (1, 2, 3):
        for n in range(1, 16):
            rl_case = len(manifest) + 1
            arms = ['RL', 'A', 'D', 'FUSION'] + (['ZERO_WEIGHT'] if k == 1 and n in EQUIVALENCE_SCENES else [])
            for arm in arms:
                manifest.append({'case_id': len(manifest) + 1, 'condition_index': k, 'condition': names[k - 1],
                                 'scene': n, 'arm': arm, 'rl_case_id': rl_case,
                                 'equivalence_check': arm == 'ZERO_WEIGHT'})
    assert len(manifest) == 183
    return manifest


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
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
                    break
                time.sleep(0.2)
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
    # Earlier zero-Plant development preflights may exist (preflight_dev_*); no launch or case may.
    OUT.mkdir(exist_ok=True)
    assert not any(p.name.startswith('case_') for p in OUT.iterdir())
    with (OUT / 'launch_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'automatic_retry': False}, f)
    started = time.time()
    monotonic_start = time.monotonic()
    protected, old, references, frozen = freeze_inputs()
    manifest = build_manifest()
    write(OUT / 'manifest.json', manifest)
    write(OUT / 'authorization.json', {
        'user_approved': True,
        'approval_text': '批准执行四算法统一测试工作包：A、D、冻结 RL、融合，5 路径 × 3 速度 × 3 工况共 180 条加 3 条等价核对，'
                         '总上限 5 小时、单条 900 秒、不重跑，不改生产代码，完成后审计、作图、写报告并更新 CURRENT_STATUS。',
        'max_closed_loop_attempts': 183, 'max_wall_seconds': TOTAL_SECONDS, 'max_case_wall_seconds': CASE_LIMIT,
        'automatic_retry': False, 'production_code_changed': False, 'training': False, 'paper_changed': False,
        'conclusion_allowed': False, 'protocol': 'docs/UNIFIED_FOUR_ALGORITHM_TEST_PROTOCOL.md'})
    env = os.environ.copy()
    java_used = Path(JAVA).is_dir()
    if java_used:
        env['MATLAB_JAVA'] = JAVA
    assert Path(MATLAB).is_file()
    quote = lambda path: str(path).replace("'", "''")
    prefix = ("root='" + quote(ROOT) + "';out='" + quote(OUT) +
              "';addpath(fullfile(root,'tests','unified_four_algorithm_20261023'));")
    write(OUT / 'launch.json', {'start_unix': started, 'deadline_unix': started + TOTAL_SECONDS,
                                'total_seconds': TOTAL_SECONDS, 'matlab_java_override': java_used,
                                'automatic_retry': False})
    stop_reason = 'ALL_DECLARED_WORK_ATTEMPTED'
    print('START preflight (zero Plant)', flush=True)
    pre = run_process(prefix + 'unified_preflight(root,out);', OUT / 'preflight', env, PREFLIGHT_LIMIT, monotonic_start)
    ok = pre['status'] == 'RETURNED' and (OUT / 'preflight/summary.json').is_file() and \
        read(OUT / 'preflight/summary.json').get('passed') is True
    print('END preflight:', 'PASSED' if ok else 'FAILED', f"{pre['elapsed_seconds']:.1f}s", flush=True)
    if not ok:
        stop_reason = 'PREFLIGHT_FAILURE_NO_TRAJECTORY'
    attempts = []
    if ok:
        for entry in manifest:
            remaining = TOTAL_SECONDS - (time.monotonic() - monotonic_start)
            if remaining <= POST_RESERVE + 60:
                stop_reason = 'GLOBAL_BUDGET_RESERVE_REACHED'
                break
            check_hashes(frozen)
            case_id = entry['case_id']
            case_dir = OUT / f'case_{case_id:03d}'
            limit = min(CASE_LIMIT, remaining - POST_RESERVE)
            attempt = dict(entry, started_unix=time.time(), wall_limit_seconds=limit,
                           status='RESERVED_NO_RETRY', automatic_retry=False)
            attempts.append(attempt)
            write(OUT / 'attempts.json', attempts)
            result = run_process(prefix + f'unified_case(root,out,{case_id});', case_dir, env, limit, monotonic_start)
            attempt.update(result)
            summary_path = case_dir / 'summary.json'
            summary = read(summary_path) if summary_path.is_file() else {}
            attempt.update(execution_status=summary.get('execution_status'),
                           analysis_status=summary.get('analysis_status'),
                           outcome=summary.get('outcome'), full_rmse_m=summary.get('full_rmse_m'))
            write(OUT / 'attempts.json', attempts)
            print(f"END {case_id:3d}/183 k={entry['condition_index']} n={entry['scene']:2d} {entry['arm']:11s} "
                  f"status={attempt['status']} exec={attempt['execution_status']} outcome={attempt['outcome']} "
                  f"rmse={attempt['full_rmse_m']} {attempt['elapsed_seconds']:.1f}s", flush=True)
            if attempt['status'] != 'RETURNED':
                stop_reason = 'CASE_' + attempt['status'] + '_NO_RETRY'
                break
            if not summary:
                stop_reason = 'MISSING_CASE_RECORD_NO_RETRY'
                break
            if summary.get('execution_status') != 'COMPLETED' or summary.get('analysis_status') != 'COMPLETED':
                stop_reason = 'CASE_EXECUTION_OR_ANALYSIS_FAILURE_NO_RETRY'
                break
    post = {}
    if attempts:
        remaining = TOTAL_SECONDS - (time.monotonic() - monotonic_start)
        print('START postprocess (reproducibility, equivalence)', flush=True)
        post['postprocess'] = run_process(prefix + 'unified_postprocess(root,out);', OUT / 'postprocess', env,
                                          max(60, min(1200, remaining - 300)), monotonic_start)['status']
        remaining = TOTAL_SECONDS - (time.monotonic() - monotonic_start)
        print('START plots', flush=True)
        post['plots'] = run_process(prefix + 'unified_plots(root,out);', OUT / 'plots', env,
                                    max(60, min(1200, remaining - 30)), monotonic_start)['status']
        print('END postprocess/plots:', post, flush=True)
    check_hashes(protected)
    check_hashes(frozen)
    check_hashes(old)
    check_hashes(references)
    write(OUT / 'protected_after.json', protected)
    write(OUT / 'numerical_work_closed.json', {
        'stop_reason': stop_reason, 'preflight_passed': ok, 'closed_loop_attempts': len(attempts),
        'maximum_closed_loop_attempts': 183, 'postprocess': post,
        'elapsed_seconds': time.monotonic() - monotonic_start, 'closed_unix': time.time(),
        'deadline_unix': started + TOTAL_SECONDS, 'automatic_retry': False,
        'protected_files_checked': len(protected), 'old_evidence_files_unchanged': len(old),
        'reference_files_unchanged': len(references)})
    print('NUMERICAL WORK CLOSED:', stop_reason, flush=True)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        if OUT.is_dir():
            write(OUT / 'launcher_failure.json', {'error': repr(error), 'time_unix': time.time(),
                                                  'automatic_retry': False})
        raise

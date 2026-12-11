"""Approved RL-U package (docs/RL_UNIFIED_COMPARE_PROTOCOL.md).

Modes: precheck (no MATLAB), protect (hash snapshot), check (pcode compile), matrix (15 frozen-RL runs once),
plots, close. Every MATLAB process is wall-clock limited and recorded in one ledger capped at 1800 s; no new
simulation starts when less than 300 s remain (kept for plotting). Run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/rl_unified_compare_20261027'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
GLOBAL, RESERVE, CASE_LIMIT = 1800, 300, 600
LIMITS = {'check': 300, 'plots': 300}
UNIFIED = ROOT / 'results/unified_four_algorithm_20261023'
ACTOR = ROOT / 'results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat'
ACTOR_SHA = 'd9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6'
RL_PATH_SOURCES = ['src/rl_td3_scenario_runner.m', 'src/fusion_shared_rl_scenario_runner.m',
                   'src/restored_shared_rl_baseline_analysis.m', 'src/restored_shared_rl_baseline_protocol.m',
                   'tests/unified_four_algorithm_20261023/unified_scenes.m',
                   'tests/unified_four_algorithm_20261023/unified_analyze.m']
APPROVAL = ('批准 RL-U：在统一平台重跑冻结 RL 15 条（复现门对照 10-23 记录），与 F、MP、MP5H 同口径比较全程与三类误差，'
            'MATLAB 总上限 30 分钟、单条 600 秒、不重跑、不训练、Plant 不动，完成后给我结论和最终图。')
PROTECT = ['src', 'docs', 'tests', 'results/unified_four_algorithm_20261023', 'results/mhe_actuator_stage4_20261025',
           'results/mhe_actuator_stage5h_20261026', 'results/rl_td3_preview_training/small_joint_20260914_212745_527',
           'results/fusion_td3_frozen_critic_training/train_20260928_084108_227']


def digest(p):
    h = hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def write(p, v):
    Path(p).write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n')


def read(p):
    return json.loads(Path(p).read_text())


def sources():
    files = [ROOT / 'docs/RL_UNIFIED_COMPARE_PROTOCOL.md'] + sorted(TEST.glob('*.m')) + [ROOT / s for s in RL_PATH_SOURCES]
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def ledger():
    p = OUT / 'matlab_ledger.json'
    return read(p) if p.exists() else []


def ledger_add(mode, name, seconds):
    e = ledger(); e.append({'mode': mode, 'name': name, 'seconds': seconds, 'finished_unix': time.time()})
    write(OUT / 'matlab_ledger.json', e)


def used():
    return sum(e['seconds'] for e in ledger())


def ensure_out():
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {
            'user_approved': True, 'approval_text': APPROVAL, 'protocol': 'docs/RL_UNIFIED_COMPARE_PROTOCOL.md',
            'matlab_total_wall_limit_seconds': GLOBAL, 'plot_reserve_seconds': RESERVE, 'case_limit_seconds': CASE_LIMIT,
            'cases': 15, 'automatic_retry': False, 'training': False, 'plant_changed': False,
            'defaults_changed': False, 'conclusion_allowed': False})


def run_process(expr, directory, limit):
    directory.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    if Path(JAVA).is_dir():
        env['MATLAB_JAVA'] = JAVA
    began = time.time()
    result = {'started_unix': began, 'wall_limit_seconds': limit, 'status': 'RESERVED_NO_RETRY'}
    write(directory / 'attempt.json', result)
    timed_out = False
    with (directory / 'console.log').open('wb') as log:
        proc = subprocess.Popen([MATLAB, '-batch', expr], stdout=log, stderr=subprocess.STDOUT,
                                env=env, cwd=str(directory), start_new_session=True)
        while proc.poll() is None:
            if time.time() - began >= limit - 3:
                timed_out = True
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL); proc.wait()
                break
            time.sleep(0.2)
    result.update(exit_code=proc.returncode, timed_out=timed_out, elapsed_seconds=time.time() - began,
                  status='TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE'))
    write(directory / 'attempt.json', result)
    return result


def expression(call, out):
    q = lambda p: str(p).replace("'", "''")
    return (f"root='{q(ROOT)}';out='{q(out)}';res='{q(OUT)}';"
            f"addpath(fullfile(root,'tests','rl_unified_compare_20261027'));{call}")


def latest(mode):
    xs = sorted(OUT.glob(f'{mode}_attempt_*'))
    return xs[-1] if xs else None


def single(mode, call):
    ensure_out()
    limit = min(LIMITS[mode], GLOBAL - used())
    assert limit > 60, 'MATLAB budget exhausted.'
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith(mode + '_attempt_'))
    d = OUT / f'{mode}_attempt_{n:02d}'
    d.mkdir()
    write(d / 'sources.json', sources())
    r = run_process(expression(call, d), d, limit)
    ledger_add(mode, d.name, r['elapsed_seconds'])
    print(f"END {d.name}: {r['status']} {r['elapsed_seconds']:.0f}s ledger {used():.0f}s", flush=True)
    return d


def precheck():
    ensure_out()
    manifest = read(UNIFIED / 'manifest.json')
    rl = {x['scene']: x['case_id'] for x in manifest if x['arm'] == 'RL' and x['condition_index'] == 1}
    s4 = ROOT / 'results/mhe_actuator_stage4_20261025/matrix'
    s5 = ROOT / 'results/mhe_actuator_stage5h_20261026/matrix'
    scenes, problems = [], []
    for n in range(1, 16):
        s = read(UNIFIED / f'case_{rl[n]:03d}/summary.json')
        f = read(s4 / f'f_k0_s{n:02d}/summary.json')
        ok = (s.get('execution_status') == 'COMPLETED' and s.get('outcome') == 'SUCCESS'
              and s.get('path_id') == f.get('path_id') and abs(s.get('speed_mps') - f.get('speed_mps')) < 1e-12)
        scenes.append({'scene': n, 'old_case_id': rl[n], 'path_id': s.get('path_id'), 'speed_mps': s.get('speed_mps'),
                       'old_outcome': s.get('outcome'), 'matches_stage4': ok})
        if not ok:
            problems.append(f'scene {n}')
    missing = [f'{arm}_{k}_s{n:02d}' for arm, base in (('f', s4), ('mp', s4), ('mp5h', s5)) for k in ('k0', 'k1', 'k2', 'k3', 'k4')
               for n in range(1, 16) if not (base / f'{arm}_{k}_s{n:02d}/series.csv').exists()]
    # Test files frozen by the 10-23 test are checked by hash; src files by time against the first 10-23 case start.
    start = min(x['started_unix'] for x in read(UNIFIED / 'attempts.json'))
    frozen = {x['path'].removeprefix('fresh_path_following/'): x['sha256'] for x in read(UNIFIED / 'frozen_sources.json')}
    changed = [p for p in RL_PATH_SOURCES if (digest(ROOT / p) != frozen[p] if p in frozen
                                              else (ROOT / p).stat().st_mtime > start)]
    plant = sorted(str(p.relative_to(ROOT)) for p in (ROOT / 'src').glob('*') if p.is_file()
                   and p.name.lower().startswith(('plant', 'sensor', 'reference_path', 'pfcs_mismatch'))
                   and p.stat().st_mtime > start)
    res = {'actor_sha256': digest(ACTOR), 'actor_ok': digest(ACTOR) == ACTOR_SHA, 'scenes': scenes,
           'scene_problems': problems, 'missing_reference_records': missing,
           'rl_path_sources_changed_since_1023': changed, 'plant_sensor_reference_sources_changed_since_1023': plant}
    res['passed'] = res['actor_ok'] and not problems and not missing and not changed and not plant
    write(OUT / 'precheck.json', res)
    print(f"PRECHECK passed={res['passed']} actor={res['actor_ok']} problems={problems} missing={len(missing)} "
          f"changed={changed} plant={plant}", flush=True)


def protect():
    ensure_out()
    files = {}
    for top in PROTECT:
        for p in sorted((ROOT / top).rglob('*')):
            if p.is_file() and p.name != '.DS_Store':
                files[str(p.relative_to(ROOT))] = digest(p)
    for p in sorted(ROOT.glob('*.m')):
        files[str(p.relative_to(ROOT))] = digest(p)
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files, f, indent=0)
    print(f'PROTECT files={len(files)}', flush=True)


def matrix():
    assert read(OUT / 'precheck.json')['passed'] is True, 'Precheck not passed.'
    d = latest('check'); assert d is not None and (d / 'compiled_clean.txt').exists(), 'Compile check not passed.'
    assert read(d / 'sources.json') == sources(), 'Sources changed since the compile check.'
    assert (OUT / 'protected_before.json').exists(), 'Protected snapshot missing.'
    with (OUT / 'matrix_reserved.json').open('x') as f:
        json.dump({'reserved_unix': time.time(), 'cases': 15, 'automatic_retry': False}, f)
    records, stop = [], ''
    for n in range(1, 16):
        name = f'rl_s{n:02d}'
        remaining = GLOBAL - used() - RESERVE
        if stop or remaining < 60:
            stop = stop or 'BUDGET_RESERVE_REACHED'
            records.append({'case': name, 'status': 'NOT_STARTED', 'reason': stop}); continue
        cd = OUT / 'matrix' / name
        r = run_process(expression(f"rlu_case(root,res,out,{n});", cd), cd, min(CASE_LIMIT, remaining))
        ledger_add('matrix', name, r['elapsed_seconds'])
        rec = dict(case=name, scene=n, **r)
        if (cd / 'summary.json').exists():
            s = read(cd / 'summary.json')
            rec.update(execution_status=s.get('execution_status'), passed=s.get('passed'), outcome=s.get('outcome'),
                       full_rmse_m=s.get('full_rmse_m'), reproduction_passed=s.get('reproduction', {}).get('passed'),
                       reproduction_max_abs=s.get('reproduction', {}).get('max_abs_difference'))
        records.append(rec)
        write(OUT / 'matrix_attempts.json', records)
        print(f"{name}: {r['status']} {r['elapsed_seconds']:.0f}s passed={rec.get('passed')} rmse={rec.get('full_rmse_m')} "
              f"repro={rec.get('reproduction_passed')} maxdiff={rec.get('reproduction_max_abs')}", flush=True)
    done = [r for r in records if r.get('status') != 'NOT_STARTED']
    write(OUT / 'matrix_summary.json', {
        'records': records, 'stop': stop, 'attempted': len(done),
        'passed': sum(1 for r in done if r.get('passed') is True),
        'reproduction_passed': sum(1 for r in done if r.get('reproduction_passed') is True),
        'matlab_ledger_seconds': used()})
    print(f'MATRIX attempted={len(done)} stop={stop or "none"} ledger={used():.0f}s', flush=True)


def protected_check():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'matlab_ledger_seconds': used(),
                                         'expected_changed': []})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'precheck':
        precheck()
    elif mode == 'protect':
        protect()
    elif mode == 'check':
        single('check', "fs=dir(fullfile(root,'tests','rl_unified_compare_20261027','*.m'));"
                        "for k=1:numel(fs),pcode(fullfile(fs(k).folder,fs(k).name));end;"
                        "fid=fopen(fullfile(out,'compiled_clean.txt'),'w');fprintf(fid,'%d',numel(fs));fclose(fid);"
                        "fprintf('CHECK %d\\n',numel(fs));")
    elif mode == 'matrix':
        matrix()
    elif mode == 'plots':
        single('plots', 'rlu_plots(root,res,out);')
    elif mode == 'close':
        protected_check()

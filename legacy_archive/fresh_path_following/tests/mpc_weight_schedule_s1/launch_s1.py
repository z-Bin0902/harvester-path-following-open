"""Approved RL-S stage S1 package (docs/RL_SCHEDULE_S1_PROTOCOL.md).

Modes: protect (hash snapshot; the three edited src files enter with their source_before hashes), check (pcode
compile), unit (repeatable after a fix), regression (3 runs once), sweep (90 runs once), plots, close. Every MATLAB
process is wall-clock limited and recorded in one ledger capped at 3 h; no new simulation starts when less than
600 s remain. Run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/mpc_weight_schedule_s1_20261027'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
GLOBAL, RESERVE, CASE_LIMIT = 10800, 600, 600
LIMITS = {'unit': 600, 'check': 300, 'plots': 300}
EDITED = ['src/anmpc_core_step.m', 'src/anmpc_sfun.m', 'src/fixed_mpc_scenario_runner.m']
REGRESSION = [('MP5H', 'K4', 8), ('MP5H', 'K2', 5), ('REGB1', 'K4', 6)]
SWEEP = [(arm, k, n) for k in ('K4', 'K0') for arm in ('B2', 'C2', 'C05') for n in range(1, 16)]
PROTECT = ['src', 'docs', 'tests', 'results/mhe_actuator_stage5h_20261026', 'results/mhe_actuator_stage4_20261025',
           'results/mhe_actuator_stage2_20261024/peff_attempt_01', 'results/unified_four_algorithm_20261023']
APPROVAL = ('批准 S1：给 MP5H 的 ANMPC 加可选激进度调度钩子（默认不变），单元测试 + 3 条回归 + 90 条潜力扫描'
            '（恒定 g=0.5、g=2、弯道触发 g=2；K0/K4 × 15 场景），MATLAB 总上限 3 小时、单条 600 秒、不重跑、不训练、'
            'Plant 不动，完成后给我结论和最终图。')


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
    files = [ROOT / e for e in EDITED] + [ROOT / 'docs/RL_SCHEDULE_S1_PROTOCOL.md']
    files += sorted(TEST.glob('*.m')) + sorted((TEST / 'source_before').glob('*.m'))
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
            'user_approved': True, 'approval_text': APPROVAL, 'protocol': 'docs/RL_SCHEDULE_S1_PROTOCOL.md',
            'matlab_total_wall_limit_seconds': GLOBAL, 'simulation_reserve_seconds': RESERVE,
            'case_limit_seconds': CASE_LIMIT, 'regression': REGRESSION, 'sweep_cases': len(SWEEP),
            'automatic_retry': False, 'training': False, 'plant_changed': False, 'defaults_changed': False,
            'conclusion_allowed': False})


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
            f"addpath(fullfile(root,'tests','mpc_weight_schedule_s1'),fullfile(root,'tests','unified_four_algorithm_20261023'));{call}")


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


def require(mode, marker, check):
    d = latest(mode)
    assert d is not None and (d / marker).exists() and check(d), f'{mode} not passed.'
    assert read(d / 'sources.json') == sources(), f'Sources changed since the latest {mode} attempt.'


def simulate(stage, cases, stop_on_failure):
    records, stop = [], ''
    for arm, k, n in cases:
        name = f'{arm.lower()}_{k.lower()}_s{n:02d}'
        remaining = GLOBAL - used() - RESERVE
        if stop or remaining < 60:
            stop = stop or 'BUDGET_RESERVE_REACHED'
            records.append({'case': name, 'status': 'NOT_STARTED', 'reason': stop})
            continue
        d = OUT / stage / name
        r = run_process(expression(f"s1_case(root,res,out,'{arm}','{k}',{n});", d), d, min(CASE_LIMIT, remaining))
        ledger_add(stage, name, r['elapsed_seconds'])
        rec = dict(case=name, arm=arm, mismatch=k, scene=n, **r)
        if (d / 'summary.json').exists():
            s = read(d / 'summary.json')
            rec.update(execution_status=s.get('execution_status'), passed=s.get('passed'), outcome=s.get('outcome'),
                       full_rmse_m=s.get('full_rmse_m'), fallback_count=s.get('fallback_count'))
        records.append(rec)
        write(OUT / f'{stage}_attempts.json', records)
        print(f"{name}: {r['status']} {r['elapsed_seconds']:.0f}s passed={rec.get('passed')} rmse={rec.get('full_rmse_m')} "
              f"fallback={rec.get('fallback_count')}", flush=True)
        if stop_on_failure(rec):
            stop = f'STOP_AFTER_{name}'
    return records, stop


def protect():
    ensure_out()
    files = {}
    for top in PROTECT:
        for p in sorted((ROOT / top).rglob('*')):
            if p.is_file() and p.name != '.DS_Store' and not str(p).startswith(str(TEST)):
                files[str(p.relative_to(ROOT))] = digest(p)
    for e in EDITED:   # pre-edit content, copied to source_before before any edit
        files[e] = digest(TEST / 'source_before' / Path(e).name)
    with (OUT / 'protected_before.json').open('x') as f:
        json.dump(files, f, indent=0)
    print(f'PROTECT files={len(files)}', flush=True)


def protected_check():
    before = read(OUT / 'protected_before.json')
    changed = sorted(k for k, v in before.items() if not (ROOT / k).exists() or digest(ROOT / k) != v)
    write(OUT / 'protected_check.json', {'files': len(before), 'changed': changed, 'matlab_ledger_seconds': used(),
                                         'expected_changed': EDITED})
    print(f'PROTECTED files={len(before)} changed={changed} ledger={used():.0f}s', flush=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'protect':
        protect()
    elif mode == 'check':
        single('check', "fs=[dir(fullfile(root,'tests','mpc_weight_schedule_s1','*.m'));dir(fullfile(root,'src','anmpc_core_step.m'));"
                        "dir(fullfile(root,'src','anmpc_sfun.m'));dir(fullfile(root,'src','fixed_mpc_scenario_runner.m'))];"
                        "for k=1:numel(fs),pcode(fullfile(fs(k).folder,fs(k).name));end;"
                        "fid=fopen(fullfile(out,'compiled_clean.txt'),'w');fprintf(fid,'%d',numel(fs));fclose(fid);"
                        "fprintf('CHECK %d\\n',numel(fs));")
    elif mode == 'unit':
        single('unit', 's1_unit(root,out);')
    elif mode == 'regression':
        require('unit', 'unit_summary_s1.json', lambda d: read(d / 'unit_summary_s1.json')['passed'] is True)
        require('check', 'compiled_clean.txt', lambda d: True)
        with (OUT / 'regression_reserved.json').open('x') as f:
            json.dump({'reserved_unix': time.time()}, f)
        records, stop = simulate('regression', REGRESSION, lambda r: r.get('passed') is not True)
        passed = not stop and all(r.get('passed') is True for r in records)
        write(OUT / 'regression_summary.json', {'records': records, 'stop': stop, 'passed': passed})
        print(f'REGRESSION passed={passed}', flush=True)
    elif mode == 'sweep':
        assert read(OUT / 'regression_summary.json')['passed'] is True, 'Regression not passed.'
        require('unit', 'unit_summary_s1.json', lambda d: read(d / 'unit_summary_s1.json')['passed'] is True)
        with (OUT / 'sweep_reserved.json').open('x') as f:
            json.dump({'reserved_unix': time.time(), 'cases': len(SWEEP), 'automatic_retry': False}, f)
        records, stop = simulate('sweep', SWEEP, lambda r: False)
        done = [r for r in records if r.get('status') != 'NOT_STARTED']
        write(OUT / 'sweep_summary.json', {'records': records, 'stop': stop, 'attempted': len(done),
                                           'passed': sum(1 for r in done if r.get('passed') is True),
                                           'matlab_ledger_seconds': used()})
        print(f'SWEEP attempted={len(done)} stop={stop or "none"} ledger={used():.0f}s', flush=True)
    elif mode == 'plots':
        single('plots', 's1_plots(root,res,out);')
    elif mode == 'close':
        protected_check()

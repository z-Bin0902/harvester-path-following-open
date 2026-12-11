"""Approved B1R package (docs/RESIDUAL_FUSION_B1R_PROTOCOL.md).

  unit        zero-Plant tests (repeatable after a fix; attempts kept)
  check       pcode compile of every B1R and residual source
  regression  default + zero-residual runs equal to stage-4 MP records; failure stops everything
  pilot       training + validation + truth test, single reservation, never retried
  plots       figures from the pilot CSV files (analysis only)
MATLAB wall time of every process is recorded in one ledger capped at 12600 s; run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/residual_fusion_b1r_20261026'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
GLOBAL = 12600
APPROVAL = ('批准 B1 修订试点：在阶段4 MP 堆栈上加可选残差块（默认不变），残差±1°、幅值约束、critic 预热 6000 条、'
            '验证场景选检查点、真值评估，MATLAB 总上限 3.5 小时，不重跑、Plant 不动，完成后报告是否值得进入 B2。')
SRC = ['src/fixed_mpc_scenario_runner.m', 'src/residual_command_runtime.m', 'src/residual_command_sfun.m']


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def write(p, v):
    Path(p).write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n')


def read(p):
    return json.loads(Path(p).read_text())


def sources():
    files = sorted(TEST.glob('*.m')) + sorted(TEST.glob('*.py')) + sorted((TEST / 'source_before').glob('*.m'))
    files += [ROOT / f for f in SRC] + [ROOT / 'docs/RESIDUAL_FUSION_B1R_PROTOCOL.md']
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def ledger():
    p = OUT / 'matlab_ledger.json'
    return read(p) if p.exists() else []


def used():
    return sum(e['seconds'] for e in ledger())


def latest(prefix):
    xs = sorted(OUT.glob(prefix + '_attempt_*'))
    return xs[-1] if xs else None


def run(mode, call, limit):
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': APPROVAL,
                                           'protocol': 'docs/RESIDUAL_FUSION_B1R_PROTOCOL.md',
                                           'matlab_total_wall_limit_seconds': GLOBAL, 'pilot_retry': False,
                                           'plant_changed': False, 'defaults_changed': False, 'conclusion_allowed': False})
    assert limit > 60, f'Not enough MATLAB budget left ({limit:.0f} s).'
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith(mode + '_attempt_'))
    d = OUT / f'{mode}_attempt_{n:02d}'
    d.mkdir()
    write(d / 'sources.json', sources())
    env = os.environ.copy()
    if Path(JAVA).is_dir():
        env['MATLAB_JAVA'] = JAVA
    q = lambda p: str(p).replace("'", "''")
    expr = f"root='{q(ROOT)}';out='{q(d)}';addpath(fullfile(root,'tests','residual_fusion_b1r'));{call}"
    began = time.time()
    write(d / 'attempt.json', {'started_unix': began, 'limit_s': limit, 'status': 'RESERVED_NO_RETRY'})
    timed_out = False
    with (d / 'console.log').open('wb') as log:
        proc = subprocess.Popen([MATLAB, '-batch', expr], stdout=log, stderr=subprocess.STDOUT, env=env,
                                cwd=str(d), start_new_session=True)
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
            time.sleep(0.5)
    elapsed = time.time() - began
    status = 'TIMEOUT' if timed_out else ('RETURNED' if proc.returncode == 0 else 'PROCESS_FAILURE')
    write(d / 'attempt.json', {'started_unix': began, 'limit_s': limit, 'elapsed_s': elapsed, 'status': status,
                               'exit_code': proc.returncode})
    entries = ledger()
    entries.append({'mode': mode, 'name': d.name, 'seconds': elapsed})
    write(OUT / 'matlab_ledger.json', entries)
    print(f'END {d.name}: {status} {elapsed:.0f}s ledger {used():.0f}s', flush=True)
    return d


def require(prefix, marker, check):
    d = latest(prefix)
    assert d is not None and (d / marker).exists(), f'{prefix} not passed.'
    assert check(d), f'{prefix} not passed.'
    # The launcher itself is excluded: it runs no MATLAB code (2026-10-26: training cap added after the gate started).
    same = lambda m: {k: v for k, v in m.items() if not k.endswith('launch_b1r.py')}
    assert same(read(d / 'sources.json')) == same(sources()), f'Sources changed since the latest {prefix} attempt.'


if __name__ == '__main__':
    mode = sys.argv[1]
    remaining = GLOBAL - used()
    if mode == 'unit':
        run('unit', 'b1r_unit(root,out);', min(600, remaining))
    elif mode == 'check':
        run('check', "fs=[dir(fullfile(root,'tests','residual_fusion_b1r','*.m'));"
                     "dir(fullfile(root,'src','residual_command_*.m'));dir(fullfile(root,'src','fixed_mpc_scenario_runner.m'))];"
                     "for k=1:numel(fs),pcode(fullfile(fs(k).folder,fs(k).name));end;"
                     "fid=fopen(fullfile(out,'compiled_clean.txt'),'w');fprintf(fid,'%d files compiled',numel(fs));fclose(fid);"
                     "fprintf('CHECK compiled=%d\\n',numel(fs));", min(300, remaining))
    elif mode == 'regression':
        require('unit', 'unit_summary_b1r.json', lambda d: read(d / 'unit_summary_b1r.json')['passed'] is True)
        require('check', 'compiled_clean.txt', lambda d: True)
        assert latest('regression') is None, 'The regression gate already ran (no retries).'
        run('regression', 'b1r_regression(root,out);', min(900, remaining))
    elif mode == 'pilot':
        require('regression', 'regression_summary.json',
                lambda d: read(d / 'regression_summary.json')['passed'] is True)
        for prior in sorted(OUT.glob('pilot_attempt_*')):
            assert 'PILOT_TRAJECTORY_STARTED' not in (prior / 'console.log').read_text(errors='ignore'), \
                'A pilot already ran.'
        n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith('pilot_attempt_'))
        with (OUT / f'pilot_reserved_{n:02d}.json').open('x') as f:
            json.dump({'reserved_unix': time.time(), 'regression_attempt': latest('regression').name}, f)
        test = 2700
        train = min(7200, remaining - 300 - test - 180)   # package: training incl. validation <= 2 h
        run('pilot', f'b1r_pilot(root,out,{train:.0f},{test});', remaining - 300)
    elif mode == 'plots':
        pilot = latest('pilot')
        q = lambda p: str(p).replace("'", "''")
        run('plots', f"b1r_plots('{q(pilot)}',fullfile('{q(OUT)}','figures'));fprintf('PLOTS done\\n');",
            min(300, remaining))

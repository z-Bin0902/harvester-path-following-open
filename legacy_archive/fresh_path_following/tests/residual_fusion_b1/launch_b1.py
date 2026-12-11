"""Approved B1 package (docs/RESIDUAL_FUSION_B1_PROTOCOL.md).

  unit   zero-Plant tests (repeatable after a fix; attempts kept)
  pilot  smoke + training pilot + paired evaluation, single attempt, never retried
  plots  figures from the pilot CSV files (analysis only)
MATLAB wall time of every process is recorded in one ledger capped at 5400 s; run under caffeinate.
"""
from pathlib import Path
import hashlib, json, os, signal, subprocess, sys, time

ROOT = Path(__file__).resolve().parents[2]
TEST = Path(__file__).resolve().parent
OUT = ROOT / 'results/residual_fusion_b1_20261025'
MATLAB = '/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA = (os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
GLOBAL = 5400
APPROVAL = ('批准 B1：融合 MPC 加渐弱稳态参考、扩展 Actor 观测、新建残差训练/评估平台（全部可选），'
            '并做不超过 1.5 小时的训练试点和短评估，不重跑、Plant 不动，完成后报告是否值得进入 B2。')


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def write(p, v):
    Path(p).write_text(json.dumps(v, ensure_ascii=False, indent=2) + '\n')


def read(p):
    return json.loads(Path(p).read_text())


def sources():
    files = sorted(TEST.glob('*.m')) + sorted(TEST.glob('*.py')) + sorted((TEST / 'source_before').glob('*.m'))
    files += [ROOT / 'src/fusion_mpc_core_step.m', ROOT / 'src/fusion_mpc_steady_reference.m',
              ROOT / 'docs/RESIDUAL_FUSION_B1_PROTOCOL.md']
    return {str(f.relative_to(ROOT)): digest(f) for f in files}


def ledger():
    p = OUT / 'matlab_ledger.json'
    return read(p) if p.exists() else []


def used():
    return sum(e['seconds'] for e in ledger())


def run(mode, call, limit):
    OUT.mkdir(exist_ok=True)
    if not (OUT / 'authorization.json').exists():
        write(OUT / 'authorization.json', {'user_approved': True, 'approval_text': APPROVAL,
                                           'protocol': 'docs/RESIDUAL_FUSION_B1_PROTOCOL.md',
                                           'matlab_total_wall_limit_seconds': GLOBAL, 'pilot_retry': False,
                                           'plant_changed': False, 'defaults_changed': False, 'conclusion_allowed': False})
    n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith(mode + '_attempt_'))
    d = OUT / f'{mode}_attempt_{n:02d}'
    d.mkdir()
    write(d / 'sources.json', sources())
    env = os.environ.copy()
    if Path(JAVA).is_dir():
        env['MATLAB_JAVA'] = JAVA
    q = lambda p: str(p).replace("'", "''")
    expr = (f"root='{q(ROOT)}';out='{q(d)}';addpath(fullfile(root,'tests','residual_fusion_b1'));{call}")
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


if __name__ == '__main__':
    mode = sys.argv[1]
    remaining = GLOBAL - used()
    if mode == 'unit':
        run('unit', 'residual_unit(root,out);', min(600, remaining))
    elif mode == 'check':
        # pcode compiles each file into the attempt folder and fails on any syntax error.
        run('check', "files=dir(fullfile(root,'tests','residual_fusion_b1','*.m'));"
                     "for k=1:numel(files),pcode(fullfile(files(k).folder,files(k).name));end;"
                     "fid=fopen(fullfile(out,'checkcode_clean.txt'),'w');fprintf(fid,'all files compiled');fclose(fid);"
                     "fprintf('CHECK compiled=%d\\n',numel(files));", min(300, remaining))
    elif mode == 'pilot':
        units = sorted(OUT.glob('unit_attempt_*'))
        assert units and read(units[-1] / 'unit_summary_b1.json')['passed'] is True, 'Unit tests not passed.'
        assert read(units[-1] / 'sources.json') == sources(), 'Sources changed since the latest unit attempt.'
        checks = sorted(OUT.glob('check_attempt_*'))
        assert checks and (checks[-1] / 'checkcode_clean.txt').exists(), 'Static check not passed.'
        # One reservation per attempt; a relaunch is allowed only if the previous attempt
        # produced no trajectory (parse/startup failure before the smoke run).
        for prior in sorted(OUT.glob('pilot_attempt_*')):
            assert 'SMOKE_STARTED' not in (prior / 'console.log').read_text(errors='ignore'), 'A pilot already ran.'
        n = 1 + sum(1 for p in OUT.iterdir() if p.name.startswith('pilot_attempt_'))
        with (OUT / f'pilot_reserved_{n:02d}.json').open('x') as f:
            json.dump({'reserved_unix': time.time(), 'unit_attempt': units[-1].name}, f)
        train = min(3600, remaining - 1200 - 400)
        run('pilot', f'residual_pilot(root,out,{train},1200);', remaining - 30)
    elif mode == 'plots':
        # Analysis only: figures from the saved CSV files of the pilot attempt that ran.
        pilot = OUT / 'pilot_attempt_02'
        q = lambda p: str(p).replace("'", "''")
        run('plots', f"b1_plots('{q(pilot)}',fullfile('{q(OUT)}','figures'));fprintf('PLOTS done\\n');",
            min(300, remaining))

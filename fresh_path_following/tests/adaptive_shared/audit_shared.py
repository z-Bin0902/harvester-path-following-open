"""Audit the controller's public inputs, registered samples and raw-file integrity."""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parents[2]

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def source_audit():
    folder = ROOT / 'src/+adaptive_shared'
    def matlab(path):
        return '\n'.join(line.partition('%')[0] for line in path.read_text().splitlines())
    api = matlab(folder / 'SharedHarvesterController.m')
    trial = matlab(Path(__file__).with_name('shared_trial.m'))
    assert "isequal(sort(fieldnames(path)),{'samples';'spacing'})" in api
    assert "validateattributes(meas,{'double'},{'size',[8 1],'finite','real'})" in api
    assert re.findall(r'st\.policy\.step\(([^)]*)\)', trial) == ['nav,path,time']
    assert "path=struct('samples',road.samples,'spacing',road.spacing)" in trial
    assert 'if arm=="schedule",schedule=road.gates(:,1:4);else,schedule=[];end' in trial
    assert 'if arm=="schedule"' in api
    for src in folder.glob('*.m'):
        body = matlab(src)
        assert not re.search(r'\b(?:truth|loadKg|actuatorBias|plantValid|road\.gates|field\.payload)\b',
                             body, flags=re.IGNORECASE), src.name
    tokens = ['self.rl.observe(meas,previous)', 'self.base.observe(meas,a,previous,path)',
              'self.base.propose(', 'self.rl.propose(t)', 'self.authority.step(',
              'fusion_command_mix(', 'self.base.commitApplied(u,a)', 'self.rl.commitApplied(u)']
    positions = [api.index(x) for x in tokens]
    assert positions == sorted(positions)
    return True

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    static_ok = source_audit()
    jobs = json.loads(Path(__file__).with_name('protocol.json').read_text())['jobs']
    rows = []
    total = common = dynamic = 0
    max_replay = max_echo = max_mix = 0.
    for j in jobs:
        rel = Path('runs', j['family'], j['scene'], str(j['seed']), j['arm'])
        mat, obj = out/rel/'trajectory.mat', out/rel/'outcome.json'
        data = loadmat(mat, simplify_cells=True)
        z = dict(zip(data['names'], data['trace'].T))
        r = json.loads(obj.read_text())
        assert all(r[k] == j[k] for k in ('family','scene','arm','seed'))
        u, up, w = z['command'], z['uPrev'], z['alpha']
        total += len(u)
        assert len(u)==r['ticks'] and np.isfinite(u).all()
        max_replay = max(max_replay, np.max(abs(up[1:] - u[:-1]), initial=0), abs(up[0]))
        max_echo = max(max_echo, np.max(z['echoError']))
        limit = 1.05 if j['family']=='E4' else np.deg2rad(32)
        assert np.max(abs(u)) <= limit+1e-12 and np.max(abs(u-up)) <= limit/10+1e-12
        both = np.isfinite(z['uBase']) & np.isfinite(z['uRL'])
        if np.any(both):
            common += np.count_nonzero(both)
            pred = (1-w[both])*z['uBase'][both]+w[both]*z['uRL'][both]
            max_mix = max(max_mix, np.max(abs(pred-u[both])))
        if j['arm']=='dynamic':
            assert np.max(abs(np.diff(w,prepend=0))) <= .15+1e-12
            assert np.all(w[z['transitions']<=20]==0)
            dynamic += len(u)
        rows.append({**{k:j[k] for k in ('family','scene','seed','arm')},
                     'directory':rel.as_posix(),'trajectory_bytes':mat.stat().st_size,
                     'trajectory_sha256':digest(mat),'outcome_sha256':digest(obj)})
    assert len(rows) == len({r['directory'] for r in rows}) == 266
    assert max(max_replay,max_echo,max_mix)<=1e-12
    with (out/'evidence_index.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    results=dict(static_input_contract=static_ok,registered_runs=len(rows),ticks=total,
                 shared_candidate_ticks=int(common),dynamic_ticks=dynamic,previous_action_max=float(max_replay),
                 actuation_echo_max=float(max_echo),mix_max=float(max_mix))
    (out/'audit.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results))
if __name__=='__main__':
    main()

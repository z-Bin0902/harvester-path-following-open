"""Seal unrounded source phases for every registered nonzero longitudinal wave."""
import json
from launch_final import ROOT, OUT, hashfile, write


def seal():
    parent=json.loads((OUT/'protocol.json').read_text())
    cases={s['id']:s for s in parent['scenes'] if s['force_n']!=0}
    exact={}
    inputs={}
    memberships={(r['suite'],r['label']):r['id'] for r in parent['membership']}
    for directory,key,suite in [('rl13_shared_omega_20261130','test','omegaH'),
                                 ('rl13_single_weight_20261130','cells','omegaN'),
                                 ('rl13_speed_fluctuation_20261130','test','waveN')]:
        file=ROOT/'results'/directory/'protocol.json'
        inputs[str(file.relative_to(ROOT))]=hashfile(file)
        for item in json.loads(file.read_text())[key]:
            s=item.get('scene',item)
            if not s.get('force_n'):continue
            i=memberships[suite,s['case_id']+'_'+s['level']]
            assert i in cases
            change={k:float(s[k]) for k in ('slow_phase','fast_phase')}
            assert all(cases[i][k]==round(v,12) for k,v in change.items())
            if i in exact:assert change==exact[i]
            exact[i]=change
    assert set(exact)==set(cases) and len(cases)==128
    protocol=dict(parent_protocol=hashfile(OUT/'protocol.json'), supersedes=list(cases), inputs=inputs,
                  membership=[],workers_shared_with_parent=True,
                  reason='Serialize both phases from the original registered double-precision inputs for every nonzero longitudinal-wave case. All other fields and every original case identifier are preserved. Superseded native outputs are diagnostic only.',
                  scenes=[dict(cases[i],**exact[i]) for i in cases])
    root=OUT/'wave_exact';root.mkdir(exist_ok=True)
    file=root/'protocol.json'
    if file.exists():assert json.loads(file.read_text())==protocol
    else:write(file,protocol)
    write(root/'lock.json',dict(protocol=hashfile(file),conditions=len(cases),fresh_runs=3*len(cases),
                                policy=parent['inputs']['results/rl13_shared_omega_20261130/candidate.mat']))
    print('Sealed unrounded source inputs for',len(cases),'conditions.')


if __name__=='__main__':seal()

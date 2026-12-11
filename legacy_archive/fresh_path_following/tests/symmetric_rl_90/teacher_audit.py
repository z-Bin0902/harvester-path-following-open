"""Tie archived examples to the applied vehicle command, teacher solve and admission mask."""
import collections
import hashlib
import json
import numpy as np
from teacher_run import OUT,ROOT,patched

def main():
    archive=OUT/'new_labels.npz'
    rows=np.load(archive,allow_pickle=False)
    plan=json.loads((OUT/'protocol.json').read_text())
    groups=collections.defaultdict(collections.Counter)
    max_offset=max_difference=0
    for c in plan:
        id=c['id'];d=np.genfromtxt(OUT/'runs'/id/'ticks.csv',names=True,delimiter=',')
        idx=rows['group']==id; keep=d['valid']>.5
        assert np.array_equal(d['t_s'][keep],rows['t'][idx])
        assert np.allclose(rows['X'][idx],np.column_stack([d[f'x{k}'][keep] for k in range(1,13)]),rtol=2e-7,atol=1e-7)
        rate=np.deg2rad(3.2)
        assert np.allclose(rows['y'][idx],(d['proposal_u'][keep]-d['prev_u'][keep])/rate,atol=3e-6)
        actual_prev=np.r_[0,d['applied_u'][:-1]]
        assert np.allclose(actual_prev,d['prev_u'],atol=1e-11)
        assert (keep==( (d['exitflag']>0) & (d['fallback']==0) )).all()
        assert abs(d['ey_m'][0]-c['ey'])<1e-8
        mode='teacher' if c['behavior']=='teacher' else 'correction'
        assert np.all(rows['source'][idx]==mode)
        counter=groups[mode];counter['trajectories']+=1;counter['valid_ticks']+=int(keep.sum())
        counter['discarded_ticks']+=int(sum(~keep))
        counter['valid_above_5cm']+=int((keep & (abs(d['ey_m'])>.05)).sum())
        counter['valid_above_5cm_after_6s']+=int((keep & (abs(d['ey_m'])>.05) & (d['t_s']>=6)).sum())
        counter['valid_above_5cm_on_arc']+=int((keep & (abs(d['ey_m'])>.05) & (abs(d['x7'])>1e-7)).sum())
        counter['valid_above_60cm']+=int((keep & (abs(d['ey_m'])>.60+1e-7)).sum())
        if mode=='correction':
            max_offset=max(max_offset,max(abs(d['ey_m'])))
            max_difference=max(max_difference,max(abs(d['proposal_u'][keep]-d['applied_u'][keep])))
    assert len(plan)==32 and len(np.unique(rows['group']))==32
    for wrapper in OUT.glob('jobs/*/*/anmpc_sfun.m'):
        assert wrapper.read_text()==patched()
    report=dict(groups=groups,training_geometries_m=sorted(set((c['radius'],c['lead_in'],c['lead_out']) for c in plan)),
                archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),max_student_ey_cm=100*max_offset,
                max_correction_command_difference_deg=np.rad2deg(max_difference),prior_command_consistency=True,
                unaltered_native_parity=json.loads((OUT/'native_parity/audit.json').read_text()))
    (OUT/'admission_audit.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()

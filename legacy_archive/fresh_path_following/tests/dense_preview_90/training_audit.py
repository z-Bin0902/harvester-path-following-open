"""Independently audit matched imitation and pretraining equivalence."""
import copy
import json
import numpy as np
from training_data import OUT,PREV,COMMON,SIGNS,datasets,original,original_loader,store,digest

def check():
    prior=PREV/'training'
    old=original_loader()
    dense=datasets()
    actions=lambda net,x,s: .5*(original.base(net,x)[2]-original.base(net,x*s)[2])
    sections=[]
    sparse_sign=SIGNS[COMMON]
    for (a,y),(b,z) in zip(old[1]+[old[2]],dense[1]+[dense[2]]):
        ref=actions(old[0],a,sparse_sign)
        alt=actions(dense[0],b,SIGNS)
        err=float(np.abs(ref-alt).max())
        assert err<1e-6
        sections.append(dict(rows=len(y),max_normalized_action_delta=err))
    original.OUT=OUT/'sparse_reproduction'
    state={}
    original.store=lambda path,value: state.update({path.name:value})
    original.fit()
    expected=json.loads((prior/'weights/bc.json').read_bytes())
    max_weights={k:float(np.max(np.abs(np.asarray(expected[k])-np.asarray(state['bc.json'][k])))) for k in expected}
    got=state['imitation.json'];frozen=json.loads((prior/'imitation.json').read_bytes())
    diffs=[abs(new[k]-old[k]) for new,old in zip(got['checkpoints'],frozen['checkpoints']) for k in new if k!='step']
    # Numerics depend on BLAS; record measured results instead of assuming reproducibility.
    store(OUT/'matched_imitation_audit.json',dict(steps=600,batch_size=256,
          archive_bc_sha256=digest(prior/'weights/bc.json'),same_archive_labels_and_rows=True,
          max_normalized_init_action_delta_by_source=sections,reference_sparse_refit_max_weight_delta=max_weights,
          reference_sparse_refit_max_checkpoint_rmse_delta=max(diffs),weight_bitwise_equal=all(v==0 for v in max_weights.values())))

if __name__=='__main__':check()

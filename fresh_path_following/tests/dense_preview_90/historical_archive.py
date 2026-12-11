"""Verify MATLAB's row alignment again after serializing the expanded teacher data."""
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'results/dense_preview_90/training'
ARCHIVE = ROOT / 'results/rl_bc_coverage_r4_20261112/data/teacher_data_M.mat'
read = runpy.run_path(str(ROOT / 'tests/force_switch/analyze.py'))['read_mat_matrices']

def main():
    keys = ('X_train', 'y_train', 'X_holdout', 'y_holdout')
    source = OUT / 'historical_dense.mat'
    dense = read(source, ['/' + name for name in keys])
    archive = read(ARCHIVE, [f'/expert{part}/{field}' for part in ('Train','Holdout') for field in ('obs','action')])
    arrays = {}
    for name in ('train','holdout'):
        prefix = '/expert' + name.capitalize() + '/'
        x = np.asarray(dense['/X_' + name], dtype=np.float32)
        y = np.asarray(dense['/y_' + name], dtype=np.float32).ravel()
        assert x.shape == (len(y), 22) and np.isfinite(x).all()
        assert np.array_equal(x[:, [*range(9),10,14,21]], archive[prefix + 'obs'])
        assert np.array_equal(y, np.asarray(archive[prefix + 'action']).ravel())
        arrays['X_' + name] = x
        arrays['y_' + name] = y
    temp = OUT / 'historical_dense.pending.npz'
    target = OUT / 'historical_dense.npz'
    np.savez_compressed(temp, **arrays)
    with np.load(temp) as loaded:
        for k,v in arrays.items():
            assert np.array_equal(loaded[k], v)
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    audit = dict(archive_sha256=digest(ARCHIVE), dense_mat_sha256=digest(source),
                 dense_npz_sha256=digest(temp), dimensions={k:v.shape for k,v in arrays.items()},
                 shared_channels_and_action_labels_exact=True)
    (OUT / 'historical_audit.json').write_text(json.dumps(audit, indent=2) + '\n')
    temp.replace(target)
    print(audit)

if __name__ == '__main__':
    main()

"""Small-step reward optimization if the initial search gives no development gain over BC."""
from train_design import *
from train_loop import fold, evaluate, WEIGHTS

SCALE=[.025,.020,.015,.010]
# First 3 rounds cover every adjustable coefficient. Last round explores coupled gains.
COORDS=[[0,1,5,11],[2,3,4,6],[7,8,9,10]]
DEV_KEYS=['fine01','fine02','fine03','fine04']

def register():
    store(OUT/'reward_amendment.json',dict(
        trigger='No genuine accepted training reward improvement in initial six rounds, or best eligible development cost >= BC. Endpoints and tests fixed; original scores all retained.',
        known_at_amendment='Initial first four training centers won; later training workers already dispatched, no development score inspected, no held-out candidate test enabled.',
        prior_rule='Supersedes forced inferior last-round perturbation and the original checkpoint-only restriction. Retains all originally computed results.',
        initialization='Use BC center for rescue. Three coordinate blocks, then four coupled directions, antithetic trials about the center. Evaluate on all six training scenes each time.',
        radii=SCALE,coordinate_indices=COORDS,seed=SEED+19,rounds=4,combined_gradient_step_multipliers=[.5,1,2],
        objective='Same .6 mean + .4 worst case across the fixed training/development split. Pick a strictly improving move only; ties keep center.',
        final_selection='Evaluate genuine fine checkpoints on the same independent development scenarios; select lowest development cost among all actually reward-improved checkpoints. BC reported as benchmark separately. If no beneficial training update exists, evaluate the best nonzero last-wave branch and flag the failure.',
        allowed_source='Only six existing TRAIN geometries and six DEV scenes; no new access to final data.'))

def rescue(base):
    rng=np.random.default_rng(SEED+19)
    theta=np.zeros(12);eligible=[]
    n_updates=0;total=0
    for e,sigma in enumerate(SCALE):
        wave=f'fine{e+1:02d}'; prefix=wave+'_search'
        if e<len(COORDS):
            dirs=np.eye(12)[COORDS[e]]
        else:
            dirs=rng.normal(size=(4,12))
            dirs/=np.linalg.norm(dirs,axis=1)[:,None]
        params={wave+'_center':theta}
        for j,d in enumerate(dirs):
            for label,sgn in [('p',1),('m',-1)]:
                params[f'{wave}_{j}{label}']=np.clip(theta+sgn*sigma*d,-.45,.45)
        for name,vec in params.items():store(WEIGHTS/(name+'.json'),fold(base,vec))
        results=evaluate(prefix,params,TRAIN)
        diff=np.array([results[f'{wave}_{j}p']['cost']-results[f'{wave}_{j}m']['cost'] for j in range(len(dirs))])
        grad=-(diff@dirs)
        grad/=max(1e-12,np.linalg.norm(grad))
        extra={f'{wave}_g{j}':np.clip(theta+c*sigma*grad,-.45,.45) for j,c in enumerate([.5,1,2])}
        for name,vec in extra.items():store(WEIGHTS/(name+'.json'),fold(base,vec))
        results.update(evaluate(prefix,extra,TRAIN));params.update(extra)
        best=min(results,key=lambda k:results[k]['cost'])
        improved=results[best]['cost']<results[wave+'_center']['cost']
        n_updates+=int(improved)
        theta=params[best]
        if n_updates:eligible.append(wave)
        store(WEIGHTS/(wave+'.json'),fold(base,theta))
        total+=len(results)*len(TRAIN)
        store(OUT/(wave+'.json'),dict(winner=best,search_wave=prefix,sigma=sigma,improved=improved,reward_updates=n_updates,
              costs={key:value['cost'] for key,value in results.items()},theta=theta.tolist(),trial_count=len(results)*len(TRAIN)))
        print(f'{wave} cost {results[wave+"_center"]["cost"]:.4f} -> {results[best]["cost"]:.4f}',flush=True)
    return eligible,total,n_updates

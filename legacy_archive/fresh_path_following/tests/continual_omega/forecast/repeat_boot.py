"""Run the already-selected short-excitation configuration on all four second-block roads."""
import itertools
import fcntl
import sys
import run_boot as boot

base=boot.base;data=boot.pool.read(boot.forecast.PRIMARY/'replication/protocol.json')
selection=boot.pool.read(boot.OUT/'selection.json')
boot.pool.immutable(boot.OUT/'replication_design.json',dict(scope='Supplementary paired comparison on all second-block roads and new seeds. Use exactly the short-excitation parameters chosen on the two original development roads; introduce no new tuning or scenes chosen by outcome.',
            original_selection_sha256=base.hashfile(boot.OUT/'selection.json'),
            second_block_sha256=base.hashfile(boot.forecast.PRIMARY/'replication/protocol.json')))
extra=boot.OUT/'secondary_pool'
if sys.argv[1]=='serve':
    boot.fleet.serve(4,study=extra,code=boot.forecast.HERE,entry='boot_extra_worker',prepare=lambda:extra.mkdir(exist_ok=True))
elif sys.argv[1]=='stop':boot.fleet.halt(extra)
elif sys.argv[1] in ('run','run_spare'):
    jobs=[]
    for sc,seed,(label,duration) in itertools.product(data['holdout'],data['seeds'],[('s20',20),('online',1e6)]):
        loc=boot.OUT/'runs/replica_cold'/'boot'/label/sc['id']/str(seed)
        jobs.append(base.job(loc,'replication',selection['bounded'],seed,sc,budget=duration))
    with (boot.OUT/'replica_dispatch.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        boot.pool.batch(jobs,boot.fleet.workers(extra if sys.argv[1]=='run_spare' else boot.OUT))

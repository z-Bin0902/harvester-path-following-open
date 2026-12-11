import json
import os
import runpy
import subprocess
import time
import numpy as np
from teacher_run import ROOT,OUT,CODE,MP,JAVA
raw=runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))['read_mat_matrices']

def main():
    d=OUT/'native_parity';d.mkdir(exist_ok=True)
    pairs=['g0_0_left_teacher','g0_0_left_raw']
    if not all((d/(case+'.mat')).exists() for case in pairs):
        start=time.monotonic()
        expr=f"addpath('{CODE}');teacher_parity('{ROOT}','{OUT}');"
        with (d/'console.log').open('wb') as f:
            proc=subprocess.run([MP,'-singleCompThread','-batch',expr],cwd=d,env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS='1'),stdout=f,stderr=subprocess.STDOUT)
        (d/'duration.json').write_text(json.dumps(dict(seconds=time.monotonic()-start,exitcode=proc.returncode)))
        assert proc.returncode == 0
    audit=[]
    for c in pairs:
        keys=['/r/logs/sensor/t','/r/logs/sensor/values','/r/logs/applied/values']
        aa,bb=[raw(f,keys) for f in (d/(c+'.mat'),OUT/'runs'/c/'run.mat')]
        def first_unique(m):
            times=np.asarray(m[keys[0]]).ravel(); keep=np.flatnonzero(np.r_[np.diff(times)>0,True])
            return times[keep],np.asarray(m[keys[1]])[:,keep],np.asarray(m[keys[2]])[:,keep]
        t,a,u=first_unique(aa);tt,b,v=first_unique(bb)
        n=min(len(t),len(tt))
        assert np.allclose(t[:n],tt[:n])
        audit.append(dict(case=c,n_valid=min(n,len(np.genfromtxt(OUT/'runs'/c/'ticks.csv',delimiter=',',skip_header=1))),
                          n_native=len(t),n_correction=len(tt),max_sensor_delta=float(np.max(abs(a[:,:n]-b[:,:n]))),
                          max_cmd_delta_rad=float(np.max(abs(u[:,:n]-v[:,:n])))))
    (d/'audit.json').write_text(json.dumps(audit,indent=2))
    print(audit)
if __name__=='__main__':main()

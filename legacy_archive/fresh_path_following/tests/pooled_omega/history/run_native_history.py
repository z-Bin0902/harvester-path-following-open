"""After the main study seals its selections, run the registered history diagnostics."""
import os
from pathlib import Path
import subprocess
import sys
import time
from dispatch_history import CODE,OUT,fleet,read,register,run
from native import ROOT

def main():
    p,h=register()
    if (OUT/'history_done.json').exists():
        return
    active=Path(read(OUT/'workers/current.json')['folders'][0]).parent
    while not (OUT/'done.json').exists():
        if (active/'end.json').exists():
            raise RuntimeError('Main MATLAB fleet stopped before sealing the blind results.')
        time.sleep(2)
    while not (active/'end.json').exists():
        time.sleep(.5)
    from launch import JAVA,MATLAB
    expr="addpath(fullfile(pwd,'tests','pooled_omega','history'));pool_history_audit(pwd,fullfile(pwd,'results','pooled_omega_20261207'),'masks');"
    subprocess.run([MATLAB,'-singleCompThread','-batch',expr],cwd=ROOT,env=dict(os.environ,MATLAB_JAVA=JAVA),check=True)
    server=subprocess.Popen([sys.executable,str(CODE/'native.py'),'serve'],cwd=ROOT)
    ready=False
    try:
        while not ready:
            ready=Path(read(OUT/'workers/current.json')['folders'][0]).parent!=active
            if not ready and server.poll() is not None:
                raise RuntimeError('History native fleet failed to start')
            time.sleep(.5)
        run(p,h)
    finally:
        if ready and server.poll() is None:fleet.halt(OUT)
        server.wait()
    assert server.returncode==0
if __name__=='__main__':
    main()

"""Run the sensor/actor parity check on a calibration geometry."""
import json
import os
from pathlib import Path
import subprocess
from runtime_build import CODE, ROOT, RUNTIME, build

build()
job=RUNTIME/f"parity{1+len(list(RUNTIME.glob('parity[0-9][0-9]'))):02d}"
job.mkdir()
matlab='/Applications/MATLAB_R2026b.app/bin/matlab'
jre=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
quote=lambda p:"'"+str(p).replace("'","''")+"'"
expr=f"addpath({quote(CODE)}); runtime_parity({quote(ROOT)});"
with (job/'console.log').open('w') as log:
    result=subprocess.run([matlab,'-singleCompThread','-batch',expr],cwd=job,stdout=log,stderr=subprocess.STDOUT,
                          env=dict(os.environ,MATLAB_JAVA=jre,OMP_NUM_THREADS="1",VECLIB_MAXIMUM_THREADS="1"))
(job/'exit.json').write_text(json.dumps({"returncode":result.returncode})+"\n")
if result.returncode: raise RuntimeError((job/'console.log').read_text()[-4000:])

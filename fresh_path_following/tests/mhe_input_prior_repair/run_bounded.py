"""Run only this package's MATLAB child under the remaining approved window."""
from pathlib import Path
import os,sys,json,time,subprocess,signal
root=Path(__file__).resolve().parents[2]
out=root/'results/mhe_input_prior_repair_20261021'
action=sys.argv[1]
assert action in ('diagnose_renewed_window','diagnose','preflight','run')
log=out/(action+'_window2_console.log')
assert not log.exists(),'Preserve the prior console record; no implicit rerun.'
cmd=['/Applications/MATLAB_R2026b.app/bin/matlab','-batch',"root='"+str(root).replace("'","''")+"'; addpath(fullfile(root,'tests','mhe_input_prior_repair')); mhe_input_prior_repair('"+action+"',root);"]
os.environ['MATLAB_JAVA']=(os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
with log.open('wb') as handle:
    proc=subprocess.Popen(cmd,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
    # Startup cap is not a new experiment budget. The diagnostic writes the
    # approved clock at its first numeric check; later stages share that clock.
    startup_deadline=time.time()+180
    while proc.poll() is None:
        renewed=out/'window2_started.json'
        try:
            deadline=json.loads(renewed.read_text())['start_unix']+10800 if renewed.exists() else startup_deadline
        except (OSError,json.JSONDecodeError):
            deadline=startup_deadline
        if time.time()>=deadline:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            (out/'outer_timeout.json').write_text(json.dumps({'action':action,'deadline_unix':deadline,'stopped_unix':time.time(),'optimization_retry':False},indent=2))
            sys.exit(124)
        time.sleep(.25)
    sys.exit(proc.returncode)

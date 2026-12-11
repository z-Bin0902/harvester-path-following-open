"""User-authorized single recovery of sandbox startup failure; no numeric retry."""
from pathlib import Path
import hashlib,json,os,signal,subprocess,sys,time
root=Path(__file__).resolve().parents[2];out=root/'results/mhe_parameter_residual_ablation_20261022'
assert not (out/'started.json').exists(),'Numeric window already started; do not reset.'
assert json.loads((out/'process_exit.json').read_text())['exit_code']==-9
assert 'neon' in (out/'console.log').read_text()
assert not (out/'authorized_recovery_console.log').exists(),'Recovery is one-time.'
for item in json.loads((out/'frozen_source.json').read_text()):
    assert hashlib.sha256((root.parent/item['path']).read_bytes()).hexdigest()==item['sha256']
(out/'recovery_authorization.json').write_text(json.dumps({
    'user_answer':'允许在原预算和范围内恢复启动','prior_optimization_calls':0,
    'prior_numeric_window_started':False,'max_calls':3600,'max_seconds':5400,
    'reason':'Sandbox denied hw.optional.neon lookup; unsandboxed read returned 1.',
    'frozen_numeric_sources_changed':False},ensure_ascii=False,indent=2)+'\n')
env=os.environ.copy();env['MATLAB_JAVA']=(os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
cmd=['/Applications/MATLAB_R2026b.app/bin/matlab','-batch',
     "root='"+str(root).replace("'","''")+"';addpath(fullfile(root,'tests','mhe_parameter_residual_ablation'));mhe_parameter_residual_ablation(root);"]
with (out/'authorized_recovery_console.log').open('wb') as handle:
    proc=subprocess.Popen(cmd,stdout=handle,stderr=subprocess.STDOUT,env=env,start_new_session=True)
    startup_deadline=time.time()+180
    while proc.poll() is None:
        start=out/'started.json'
        try:deadline=json.loads(start.read_text())['start_unix']+5400 if start.exists() else startup_deadline
        except (OSError,json.JSONDecodeError):deadline=startup_deadline
        if time.time()>=deadline:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            (out/'recovery_timeout.json').write_text(json.dumps({'stopped_unix':time.time(),'deadline_unix':deadline}))
            sys.exit(124)
        time.sleep(.25)
    (out/'recovery_process_exit.json').write_text(json.dumps({'exit_code':proc.returncode,'finished_unix':time.time()},indent=2)+'\n')
    print('Authorized MATLAB process exit:',proc.returncode)
    sys.exit(proc.returncode)

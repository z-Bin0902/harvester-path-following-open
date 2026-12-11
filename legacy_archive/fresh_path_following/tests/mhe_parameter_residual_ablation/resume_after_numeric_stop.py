"""One explicit recovery; cumulative cap 3629, original absolute deadline."""
from pathlib import Path
import hashlib,json,os,signal,subprocess,sys,time,shutil
root=Path(__file__).resolve().parents[2];test=Path(__file__).resolve().parent
original=root/'results/mhe_parameter_residual_ablation_20261022';out=original/'authorized_completion'
budget=json.loads((original/'budget.json').read_text())
assert budget['calls']==429 and budget['status']=='stopped_no_retry'
deadline=budget['start_unix']+5400;assert time.time()<deadline
assert not out.exists(),'Only one authorized completion attempt.'
for item in json.loads((original/'frozen_source.json').read_text()):
    assert hashlib.sha256((root.parent/item['path']).read_bytes()).hexdigest()==item['sha256']
out.mkdir();(out/'calls').mkdir();(out/'source_tested').mkdir()
authorization={'user_answer':'允许完整补齐，上限3629次，原窗口不重置','previous_calls':429,
    'complete_prior_cases_reused':4,'incomplete_attempt_calls':29,'remaining_calls':3200,
    'max_calls':3629,'start_unix':budget['start_unix'],'deadline_unix':deadline,
    'performance_thresholds_unchanged':True,'numeric_algorithm_unchanged':True,
    'correction':'Use original 1e-6 feasibility tolerance for fixed-w audit; persist unique call records.',
    'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0,'automatic_retry':False}
(out/'authorization.json').write_text(json.dumps(authorization,ensure_ascii=False,indent=2)+'\n')
sources=[test/'mhe_parameter_residual_ablation_resume.m',test/'mhe_ablation_solve.m',Path(__file__).resolve()]
manifest=[]
for p in sources:
    shutil.copy2(p,out/'source_tested'/p.name)
    manifest.append({'path':str(p.relative_to(root.parent)),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
(out/'frozen_source.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
env=os.environ.copy();env['MATLAB_JAVA']=(os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
cmd=['/Applications/MATLAB_R2026b.app/bin/matlab','-batch',
    "root='"+str(root).replace("'","''")+"';addpath(fullfile(root,'tests','mhe_parameter_residual_ablation'));mhe_parameter_residual_ablation_resume(root);"]
with (out/'console.log').open('wb') as f:
    proc=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,env=env,start_new_session=True)
    while proc.poll() is None:
        if time.time()>=deadline:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            (out/'outer_timeout.json').write_text(json.dumps({'deadline_unix':deadline,'stopped_unix':time.time()}))
            sys.exit(124)
        time.sleep(.25)
    (out/'process_exit.json').write_text(json.dumps({'exit_code':proc.returncode,'finished_unix':time.time()},indent=2)+'\n')
    print('Completion process exit:',proc.returncode);sys.exit(proc.returncode)

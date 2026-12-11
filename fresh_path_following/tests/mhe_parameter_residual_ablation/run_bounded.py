"""Single authorized MATLAB run, protected inputs, absolute 90-minute limit."""
from pathlib import Path
import hashlib,json,os,signal,subprocess,sys,time,shutil
root=Path(__file__).resolve().parents[2]
workspace=root.parent
out=root/'results/mhe_parameter_residual_ablation_20261022'
base=root/'results/mhe_input_prior_repair_20261021'
test=Path(__file__).resolve().parent

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

def entry(path):
    return {'path':str(path.relative_to(workspace)),'bytes':path.stat().st_size,'sha256':digest(path)}

def dump(name,value):
    (out/name).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')

action=sys.argv[1]
if action=='prepare':
    assert not out.exists(),'Do not replace an existing evidence directory.'
    out.mkdir()
    protected={workspace/x['path'] for x in json.loads((base/'protected_before.json').read_text())}
    protected.update(root.joinpath('src').rglob('*.m'))
    protected.update([root/'docs/PROJECT_CONTRACT.md',root/'docs/THEORY_GATES.md'])
    assert all('历史归档' not in str(p) and '备份_工程蓝本原始版' not in str(p) for p in protected)
    dump('protected_before.json',[entry(p) for p in sorted(protected)])
    seal=json.loads((base/'seal_manifest.json').read_text())
    inputs=[]
    for item in seal['files']:
        p=base/item['path'];assert digest(p)==item['sha256'],'Sealed baseline changed: '+str(p)
        inputs.append(entry(p))
    dump('baseline_before.json',inputs)
    source=list(test.glob('*.m'))+list(test.glob('*.py'))+[root/'docs/MHE_PARAMETER_RESIDUAL_ABLATION_PROTOCOL.md']
    dump('frozen_source.json',[entry(p) for p in sorted(source)])
    (out/'source_tested').mkdir()
    for p in source:shutil.copy2(p,out/'source_tested'/p.name)
    dump('authorization.json',{'user_approved':True,'max_optimizations':3600,'max_seconds':5400,
         'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0,
         'baseline_reused':True,'automatic_retry':False,'automatic_tuning':False})
    print('Prepared protected and frozen manifests. No MATLAB or optimization executed.')
elif action=='run':
    for item in json.loads((out/'frozen_source.json').read_text()):
        assert digest(workspace/item['path'])==item['sha256'],'Frozen source changed.'
    log=out/'console.log';assert not log.exists() and not (out/'started.json').exists(),'No automatic rerun.'
    env=os.environ.copy()
    env['MATLAB_JAVA']=(os.environ.get('MATLAB_JAVA') or '/private/tmp/mhe_input_prior_runtime_20261022/jdk-17.0.20.1+1-jre/Contents/Home')
    command=['/Applications/MATLAB_R2026b.app/bin/matlab','-batch',
        "root='"+str(root).replace("'","''")+"';addpath(fullfile(root,'tests','mhe_parameter_residual_ablation'));mhe_parameter_residual_ablation(root);"]
    with log.open('wb') as handle:
        proc=subprocess.Popen(command,stdout=handle,stderr=subprocess.STDOUT,env=env,start_new_session=True)
        startup_deadline=time.time()+180
        while proc.poll() is None:
            start=out/'started.json'
            try:deadline=json.loads(start.read_text())['start_unix']+5400 if start.exists() else startup_deadline
            except (OSError,json.JSONDecodeError):deadline=startup_deadline
            if time.time()>=deadline:
                os.killpg(proc.pid,signal.SIGTERM)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                dump('outer_timeout.json',{'stopped_unix':time.time(),'deadline_unix':deadline,'retry':False})
                sys.exit(124)
            time.sleep(.25)
        dump('process_exit.json',{'exit_code':proc.returncode,'finished_unix':time.time()})
        print('MATLAB process exit:',proc.returncode)
        sys.exit(proc.returncode)
elif action=='audit':
    checked={}
    for name in ('protected_before.json','baseline_before.json','frozen_source.json'):
        rows=json.loads((out/name).read_text());bad=[]
        for item in rows:
            p=workspace/item['path']
            if not p.is_file() or digest(p)!=item['sha256']:bad.append(item['path'])
        checked[name]={'checked':len(rows),'changed':bad}
    checked['passed']=all(not x['changed'] for x in checked.values())
    dump('integrity_report.json',checked);print(json.dumps(checked,ensure_ascii=False))
    assert checked['passed']
else:raise ValueError(action)

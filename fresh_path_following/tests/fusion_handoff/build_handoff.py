"""Adapt the verified fusion wiring only at the authority and native snapshot interfaces."""
from handoff_study import CODE,OUT,PILOT,ROOT,hashfile

def produce(filename,text):
    folder=OUT/"runtime";folder.mkdir(parents=True,exist_ok=True)
    path=folder/filename
    if path.exists() and path.read_text()==text:return
    path.write_text(text)

def replace(text,a,b,n=1):
    assert text.count(a)==n,(a,text.count(a))
    return text.replace(a,b)

def build():
    source=PILOT/"runtime/fusion13_runner.m"
    assert hashfile(source)=="ea082cefd37b2e5b17f3356ac6c9ddb4facf49c1a31c9d06371a0ede8966278a"
    t=source.read_text()
    for a,b,n in [
        ("function run = fusion13_runner(","function run = handoff_runner(",1),
        ("longitudinalForce, fusion)","longitudinalForce, fusion, job)",1),
        ("elseif nargin == 13","elseif nargin == 14",1),
        ("'fusion13_sfun'","'handoff_sfun'",2),
        ("numel(fusion13_trace_names())","numel(handoff_trace_names())",1),
        ("model = uniqueHarnessModelName();","model = 'PFCS_FusionHandoff20261202';",1),
        ("    simOut = sim(simIn);","""    simIn=simIn.setModelParameter('StopTime',num2str(job.stop_s,'%.15g'));
    if strcmp(job.arm,'capture')
        simIn=simIn.setModelParameter('SaveFinalState','on','SaveOperatingPoint','on','FinalStateName','handoffOperatingPoint');
    else
        stored=load(job.checkpoint_file,'op');
        assert(isa(stored.op,'Simulink.op.ModelOperatingPoint') && abs(stored.op.snapshotTime-job.checkpoint_s)<1e-8);
        simIn=simIn.setInitialState(stored.op);
    end
    simOut=sim(simIn);
    if strcmp(job.arm,'capture')
        op=simOut.get('handoffOperatingPoint');
        assert(isa(op,'Simulink.op.ModelOperatingPoint') && abs(op.snapshotTime-job.checkpoint_s)<1e-8);
        dest=char(job.checkpoint_file); partial=[dest '.partial.mat'];
        save(partial,'op','-v7.3');movefile(partial,dest,'f');
    end""",1),
        ("termination = determineLogicalTermination(log, tEnd);","termination = determineLogicalTermination(log, job.stop_s);",1),
    ]:t=replace(t,a,b,n)
    produce("handoff_runner.m",t)
    source=ROOT/"tests/fusion13_pilot/fusion13_sfun.m"
    assert hashfile(source)=="f0f78fe1f77446770561a6d9a9cffd29057377cb0212632d1a5a55dc28d8941c"
    t=source.read_text()
    for a,b in [
        ("function fusion13_sfun(b)","function handoff_sfun(b)"),
        ("numel(fusion13_trace_names())","numel(handoff_trace_names())"),
        ("b.Dwork(k).Dimensions=14","b.Dwork(k).Dimensions=15"),
        ("h=zeros(14,1);","h=zeros(15,1);"),
        ("[applied,h,trace]=fusion13_step(","[applied,h,trace]=handoff_step(b.CurrentTime,"),
    ]:t=replace(t,a,b)
    produce("handoff_sfun.m",t)

if __name__=="__main__":build()

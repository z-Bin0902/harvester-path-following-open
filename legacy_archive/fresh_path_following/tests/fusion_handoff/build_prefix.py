"""Use the registered full-prefix fallback while leaving the original transport audit intact."""
from handoff_study import CODE,OUT,PILOT,ROOT,read,hashfile,write
from build_handoff import replace,produce

def build():
    source=(OUT/"runtime/handoff_runner.m").read_text()
    t=replace(source,"function run = handoff_runner(","function run = prefix_runner(")
    t=replace(t,"model = 'PFCS_FusionHandoff20261202';","model = 'PFCS_FusionPrefix20261202';")
    t=replace(t,"variables.fusion=fusion;","variables.prefix_stop=job.stop_s; variables.fusion=fusion;")
    t=replace(t,"assignin(mw,'fmpsr_fusion',variables.fusion);",
              "assignin(mw,'fmpsr_fusion',variables.fusion); assignin(mw,'handoff_stop_s',variables.prefix_stop);")
    t=replace(t,"    assertHarnessIntegrity(model, variables.shadow);","""    add_block('simulink/Sources/Digital Clock',[model '/End Clock'],'SampleTime','0.2');
    add_block('simulink/Logic and Bit Operations/Compare To Constant',[model '/End Of Evaluation'],'relop','>=','const','handoff_stop_s-1e-8');
    add_block('simulink/Sinks/Stop Simulation',[model '/Stop Evaluation']);
    add_line(model,'End Clock/1','End Of Evaluation/1');add_line(model,'End Of Evaluation/1','Stop Evaluation/1');
    assertHarnessIntegrity(model, variables.shadow);""")
    i=t.index("    simIn=simIn.setModelParameter('StopTime'")
    e=t.index("    log = parseSimulationLogs",i)
    t=t[:i]+"""    % Use the original full horizon for initialization and all sensor buffers.
    % A 5 Hz digital clock stops evaluation only after the scored exit.
    simIn=simIn.setModelParameter('OperatingPointLogging','on','OperatingPointLoggingMethod','sim-times', ...
        'OperatingPointLoggingTimes',double(job.checkpoint_s), ...
        'OperatingPointLoggingFile',fullfile(job.directory,'working_point.mat'),'OperatingPointLoggingMaxPoints','1');
    simOut=sim(simIn);
    prefix_store_state(simOut,job);
"""+t[e:]
    produce("prefix_runner.m",t)
    t=(CODE/"handoff_case.m").read_text()
    t=replace(t,"function handoff_case(","function prefix_case(")
    t=t.replace("handoff_runner(","prefix_runner(")
    # Each complete cold run returns a full native prefix but its analysis export starts at the decision window.
    produce("prefix_case.m",t)
    lock={str(p.relative_to(ROOT)):hashfile(p) for p in [OUT/"runtime/prefix_runner.m",OUT/"runtime/prefix_case.m",
          CODE/"prefix_store_state.m",CODE/"prefix_worker.m",CODE/"build_prefix.py",CODE/"handoff_step.m",
          CODE/"handoff_schedule.m",OUT/"protocol.json",OUT/"implementation.json"]}
    f=OUT/"prefix_implementation.json"
    if f.exists() and read(f)!=lock:
        assert not any(OUT.glob("continuous/**/result.json"))
        old=OUT/f"prefix_setup_attempt{len(list(OUT.glob('prefix_setup_attempt*.json')))+1:02d}.json"
        write(old,read(f))
    write(f,lock)

if __name__=="__main__":build()

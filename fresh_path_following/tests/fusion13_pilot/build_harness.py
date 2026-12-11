"""Derive an isolated wiring adapter from the exact runners used by the frozen baselines."""
from experiment import CODE, ROOT, OUT, hashfile, read, write


def generate(source, original_hash, name, changes):
    assert hashfile(source) == original_hash, source
    text = source.read_text()
    for before, after in changes:
        assert text.count(before) == 1, (name, before)
        text = text.replace(before, after)
    target = OUT / "runtime" / name
    target.parent.mkdir(exist_ok=True)
    if target.exists():
        assert target.read_text() == text
    else:
        target.write_text(text)
    return target


def build():
    solver = ROOT / "src/anmpc_sfun.m"
    candidate = generate(solver, "ec8f9afa60f35ca93d9cd5b69814b22a8498bf8657f456f163107923f50e9111",
                         "fusion13_candidate_sfun.m", [
        ("function anmpc_sfun(block)", "function fusion13_candidate_sfun(block)"),
        ("block.NumInputPorts = 2 + double(actuatorFromMhe(acfg));",
         "assert(actuatorFromMhe(acfg));\nblock.NumInputPorts = 4;"),
        ("block.OutputPort(1).Dimensions = 1;",
         "block.InputPort(4).Dimensions=1;\nblock.InputPort(4).DirectFeedthrough=true;\n"
         "block.InputPort(4).SamplingMode='Sample';\nblock.OutputPort(1).Dimensions = 1;"),
        ("misc = block.Dwork(3).Data;",
         "misc = block.Dwork(3).Data;\n% Both candidates receive the previous command sent to the vehicle.\n"
         "misc(1) = block.InputPort(4).Data;"),
    ])
    source = ROOT / "results/rl13_speed_fluctuation_20261130/runtime/wave_mpc_runner.m"
    runner = generate(source, "f97c46b5d1e94bba194629dc23ea27ad7bad591a6430a2a656655e14c0adf1f2",
                      "fusion13_runner.m", [
        ("function run = wave_mpc_runner(", "function run = fusion13_runner("),
        ("shadowOptions, plantVariant, longitudinalForce)", "shadowOptions, plantVariant, longitudinalForce, fusion)"),
        ("elseif nargin == 12", "elseif nargin == 13"),
        ("variables.longitudinal_force=longitudinalForce;",
         "assert(isMheMpcAuthority(shadow) && shadow.estimator_profile==\"JOINT_PAPER\" && ...\n"
         "    actuatorIdentificationOn(shadow) && mpcActuatorFromMhe(shadow) && ~residualOn(shadow));\n"
         "variables.fusion=fusion; meta.allocation_rule=fusion.mode; meta.actor_sha256=fusion.sha256;\n"
         "variables.longitudinal_force=longitudinalForce;"),
        ("assignin(mw,'fmpsr_longitudinal',variables.longitudinal_force);",
         "assignin(mw,'fmpsr_longitudinal',variables.longitudinal_force);\nassignin(mw,'fmpsr_fusion',variables.fusion);"),
        ("[controller '/MPC'],'FunctionName','anmpc_sfun'", "[controller '/MPC'],'FunctionName','fusion13_candidate_sfun'"),
        ("applied='MPC/1';",
         "add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...\n"
         "    [controller '/Authority'],'FunctionName','fusion13_sfun','Parameters','fmpsr_fusion,fmpsr_path,fmpsr_refCfg');\n"
         "addWorkspaceLog(controller,'Authority Trace','fmpsr_authority',[570 350 660 375]);\napplied='Authority/1';"),
        ("'MPC/2','Controller Diagnostic/1';'MHE/1','MHE Estimate/1';",
         "'Authority/2','Controller Diagnostic/1';'MHE/1','MHE Estimate/1';"),
        ("for i=1:size(edges,1)",
         "edges=[edges;{'Sensor Sync/1','Authority/1';'MHE/1','Authority/2';'MPC/1','Authority/3'; ...\n"
         "    'MPC/2','Authority/4';'Applied Command Delay/1','Authority/5'; ...\n"
         "    'Applied Command Delay/1','MPC/4';'Authority/3','Authority Trace/1'}];\nfor i=1:size(edges,1)"),
        ("assert(strcmp(get_param([controller '/MPC'],'FunctionName'),'anmpc_sfun'));",
         "assert(strcmp(get_param([controller '/MPC'],'FunctionName'),'fusion13_candidate_sfun'));"),
        ("numel(mp.Inport)==2+double(mpcActuatorFromMhe(shadow))", "numel(mp.Inport)==4"),
        ("    applied=mp.Outport(1);",
         "    allocation=[controller '/Authority']; fp=get_param(allocation,'PortHandles');\n"
         "    dp=get_param([controller '/Applied Command Delay'],'PortHandles');\n"
         "    assert(strcmp(get_param(allocation,'FunctionName'),'fusion13_sfun') && numel(fp.Inport)==5);\n"
         "    sources=[sp.Outport(1),hp.Outport(1),mp.Outport(1),mp.Outport(2),dp.Outport(1)];\n"
         "    for k=1:5, requireInputFromPort(fp.Inport(k),sources(k),'Wrong authority input.'); end\n"
         "    requireInputFromPort(mp.Inport(4),dp.Outport(1),'MPC must use the previous applied command.');\n"
         "    requireInputFromPort(singleInport([controller '/Controller Diagnostic']),fp.Outport(2),'Applied diagnostic source.');\n"
         "    requireInputFromPort(singleInport([controller '/Authority Trace']),fp.Outport(3),'Allocation trace source.');\n"
         "    applied=fp.Outport(1);"),
        ("log.applied.named.deltaCmd = log.applied.values(:, 1);",
         "log.applied.named.deltaCmd = log.applied.values(:, 1);\n"
         "log.authority=readWorkspaceLog(simOut,'fmpsr_authority',numel(fusion13_trace_names()));"),
    ])
    return [candidate, runner, solver, source]


if __name__ == "__main__":
    files = build() + [CODE / f for f in (
        "fusion13_sfun.m", "fusion13_step.m", "fusion13_trace_names.m", "fusion13_case.m",
        "fusion13_worker.m", "experiment.py", "build_harness.py",
    )] + [ROOT / "src" / f for f in ("fusion_command_mix.m", "fusion_trust_step.m", "anmpc_core_step.m",
                                     "mhe_joint_sfun.m", "rl_td3_preview_action.m")] + [
        ROOT / "results/dense_preview_90/runtime/harness/dense_runtime_observation.m",
        ROOT / "results/rl13_shared_omega_20261130/candidate.mat", OUT / "protocol.json",
    ]
    hashes = {str(f.relative_to(ROOT)): hashfile(f) for f in files}
    lock = OUT / "implementation.json"
    if lock.exists():
        assert read(lock) == hashes
    else:
        write(lock, hashes)
    print("Verified fusion wiring and implementation fingerprints.")

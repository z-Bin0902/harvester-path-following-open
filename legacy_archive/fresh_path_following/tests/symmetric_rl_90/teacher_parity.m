function teacher_parity(root,out)
% Native, uninstrumented Plant run for one expert and one on-policy student.
addpath(root,fullfile(root,'src'));
assert(strcmp(which('anmpc_sfun'),fullfile(root,'src','anmpc_sfun.m')));
Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'),'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true);
z=load(fullfile(root,'results','mpc_confirm_c1_20261028','matrix','mpg_k0_s06','predeclared.mat'),'declaration');dec=z.declaration;
a=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','roll_M_s04','c1_s06','predeclared.mat'),'rctx');
weights=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
cases=jsondecode(fileread(fullfile(out,'protocol.json')));
for j=1:2
    c=cases(j); p=reference_path_library("turn_"+string(c.side),struct('radius',c.radius,'arcAngle',pi/2,'leadIn',c.lead_in,'leadOut',c.lead_out));
    init=dec.initial_errors;init.ey=c.ey;init.ePsi=deg2rad(c.epsi);dur=p.totalLength+30;
    raw=init_pfcs18_params();raw.plant.Calpha0=raw.plant.Calpha0*1.1;
    f=struct('time_s',[0;1;dur],'lateral_force_n',[0;0;0],'application_height_m',1);
    v=pfcs_mismatch_plant("constant_load_force_test",raw,0,0,f);
    if strcmp(c.behavior,'teacher')
        r=fixed_mpc_scenario_runner(p,1,"variant","SENS-IDEAL-SYNC",c.seed,init,struct(),dur,dec.run_context,dec.shadow,v);
    else
        assert(strcmp(c.behavior,'raw'));
        r=rl_td3_scenario_runner(p,1,"variant","SENS-IDEAL-SYNC",c.seed,init,dur,weights.policy,struct(),a.rctx,v);
    end
    assert(r.execution_status=="COMPLETED" && r.termination.logical_reason=="PATH_END_REACHED");
    save(fullfile(pwd,[c.id '.mat']),'r','c','-v7.3');
    fprintf('NATIVE PARITY FINISH %s\n',c.id);
end
end

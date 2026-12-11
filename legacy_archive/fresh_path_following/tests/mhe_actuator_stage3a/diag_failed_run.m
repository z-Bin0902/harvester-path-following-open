function diag_failed_run(root,out,tEnd,label)
%DIAG_FAILED_RUN Stage-3A diagnosis of the stage-2 case a2_c1_s12 (no code change).
% Repeats the identical call (Fixed-MPC second order, P_eff, baseline,
% double omega 2.0 m/s) with the stop time cut before the recorded solver
% failure at 98.971 s. MaxStep is fixed at 0.01 s, so the trajectory up to
% tEnd is the one that failed. Exports Truth, controller and command logs.
root=char(root); out=char(out); label=char(label);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
dirOut=fullfile(out,label); assert(~isfolder(dirOut),'No repeated diagnostic run.'); mkdir(dirOut);
P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));
peff=struct('wn',P.P_eff.wn,'zeta',P.P_eff.zeta,'offset_deg',P.P_eff.offset_deg);
S=unified_scenes(root); d=S.scenes{12}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
shadow=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second",'mpc_actuator_parameters',peff);
fixed_mpc_scenario_runner('reset'); watch=tic;
r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
    struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',1.1),tEnd,ctx,shadow,[]);
elapsed=toc(watch); fixed_mpc_scenario_runner('reset');
save(fullfile(dirOut,'run.mat'),'r','elapsed','-v7.3');
fprintf('DIAG %s termination=%s truth=%d final=%.4f elapsed=%.1f\n',label,string(r.termination.logical_reason), ...
    numel(r.logs.truth.t),r.termination.simulation_final_time_s,elapsed);
if isempty(r.logs.truth.t), return; end
T=r.logs.truth; names=fieldnames(T.named);
M=[T.t(:),T.values]; writematrix(M,fullfile(dirOut,'truth.csv'));
fid=fopen(fullfile(dirOut,'truth_columns.txt'),'w'); fprintf(fid,'t\n'); fprintf(fid,'%s\n',names{:}); fclose(fid);
c=r.logs.controller; writematrix([c.t(:),c.values,r.logs.applied.values(:,1)],fullfile(dirOut,'controller.csv'));
end

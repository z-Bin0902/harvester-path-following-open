function run_search(jobFile)
% Run one batch declared by launch.py. Search and selection see measured feedback only.
recordJson(fullfile(pwd,'matlab_entered.json'),struct('entered',true));
job=jsondecode(fileread(jobFile));
root=char(job.root); out=char(job.out);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','rl_plant_mismatch_pm1'));
z=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
original=z.policy;
assert(~original.UseExplorationPolicy && original.cfg.Ts==.2,'Unexpected policy configuration.');
net=original.actor; tab=net.Learnables;
widx=find(tab.Layer=="output" & tab.Parameter=="Weights");
bidx=find(tab.Layer=="output" & tab.Parameter=="Bias");
assert(isscalar(widx) && isscalar(bidx) && numel(tab.Value{widx})==64 && numel(tab.Value{bidx})==1);
if strcmp(job.mode,'export')
    names=["hidden1","hidden2","output"]; network=struct();
    for j=1:numel(names)
        w=tab.Layer==names(j) & tab.Parameter=="Weights"; b=tab.Layer==names(j) & tab.Parameter=="Bias";
        network.(sprintf('w%d',j))=double(extractdata(tab.Value{w}));
        network.(sprintf('b%d',j))=double(extractdata(tab.Value{b}));
    end
    recordJson(fullfile(out,'network.json'),network); return;
end
if strcmp(job.mode,'lock')
    policy=replaceHead(original,job.head,widx,bidx);
    for j=setdiff(1:height(tab),[widx,bidx])
        assert(isequal(tab.Value{j},policy.actor.Learnables.Value{j}),'Hidden weights changed.');
    end
    actor=policy.actor; %#ok<NASGU>
    dest=fullfile(out,'candidate.mat'); assert(~isfile(dest),'Candidate already locked.');
    temp=[dest '.partial.mat']; save(temp,'policy','actor','-v7.3'); movefile(temp,dest); return;
end
C=c1_scenes(root);
peff=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json')));
for n=1:numel(job.cases)
    c=job.cases(n); folder=fullfile(out,'runs',char(c.id));
    if isfile(fullfile(folder,'score.json')), continue; end
    if ~isfolder(folder), mkdir(folder); end
    if ~isfile(fullfile(folder,'declaration.json')), recordJson(fullfile(folder,'declaration.json'),c); end
    if ismember(string(c.phase),["regression","blind"]) && strcmp(c.arm,'RL')
        locked=load(fullfile(out,'candidate.mat'),'policy'); policy=locked.policy;
        assert(isequal(policy.actor.Learnables.Value{widx},dlarray(single(reshape(c.head(1:64),1,64)))) ...
            && isequal(policy.actor.Learnables.Value{bidx},dlarray(single(c.head(65)))),'Locked head mismatch.');
    else
        policy=replaceHead(original,c.head,widx,bidx);
    end
    try
        oneCase(c,policy,C,peff.P_eff,folder);
    catch ME
        diag=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
            'detail',string(getReport(ME,'extended','hyperlinks','off')));
        recordJson(fullfile(folder,sprintf('error_%s.json',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')))),diag);
        rethrow(ME);
    end
    fprintf('CASE %s complete\n',c.id);
end
end

function p=replaceHead(p,head,wi,bi)
net=p.actor;
net.Learnables.Value{wi}=dlarray(reshape(single(head(1:64)),1,64));
net.Learnables.Value{bi}=dlarray(single(head(65)));
p.actor=net;
end

function oneCase(c,p,C,pe,folder)
s=c.scene; d=C.scenes{double(s.template)}; init=C.initial_errors; a=d.row;
if ~strcmp(c.phase,'regression')
    opts=struct('radius',s.radius,'arcAngle',deg2rad(s.angle),'insert',s.insert, ...
        'leadIn',s.lead,'leadOut',s.tail,'length',s.line,'rowSpacing',3,'transitionLength',3);
    d.path=reference_path_library(string(s.path),opts);
    if isfield(d.path,'characterizationId'), d.path.characterizationId=string(s.id); end
    a.scenario_order=s.order; a.path_id=string(s.id); a.random_seed=s.seed; a.speed_mps=s.speed;
    a.requested_duration_s=d.path.totalLength/a.speed_mps+30;
    if has(a,'path_total_length_m'), a.path_total_length_m=d.path.totalLength; end
    if has(a,'path_segment_count'), a.path_segment_count=d.path.nSegments; end
    d.row=a; init=struct('s',2,'ey',s.ey,'ePsi',deg2rad(s.psi));
end
[override,loadId,variant,rho,payload]=plantInputs(string(s.condition));
ctx=struct('wall_clock_limit_s',560,'plant_solver',"ode15s",'controller_interface',"ORIGINAL", ...
    'study_purpose',"RL_CLOSED_LOOP_SEARCH_20261124",'training_exploration',false);
rawFile=fullfile(folder,'rollout.mat');
if isfile(rawFile)
    saved=load(rawFile,'r','elapsed'); r=saved.r; elapsed=saved.elapsed;
else
    t0=tic;
    if strcmp(c.arm,'RL')
        r=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            init,a.requested_duration_s,p,override,ctx,variant);
    else
        [mpctx,sh]=fixedOptions(C.unified.weights,a.speed_mps,string(s.condition),pe);
        fixed_mpc_scenario_runner('reset');
        r=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            init,override,a.requested_duration_s,mpctx,sh,variant);
    end
    elapsed=toc(t0);
    tmp=fullfile(folder,'rollout.partial.mat'); save(tmp,'r','elapsed','-v7.3'); movefile(tmp,rawFile);
end
score=struct('id',string(c.id),'phase',string(c.phase),'scene',string(s.id),'arm',string(c.arm), ...
    'condition',string(s.condition),'path',string(s.path),'speed_mps',double(a.speed_mps), ...
    'wall_s',elapsed,'rho_calpha',rho,'payload_kg',payload,'complete',false,'measured_cm',NaN, ...
    'observer_ok',false,'ticks',0,'truth_isolated',false,'termination',"UNAVAILABLE",'runner_status',"");
if isfield(r,'execution_status'), score.runner_status=string(r.execution_status); end
if ~isfield(r,'termination') || ~isfield(r,'logs') || ~isfield(r.logs,'controller') || isempty(r.logs.controller.t)
    if isfield(r,'error_message'), score.error_message=string(r.error_message); end
    if isfield(r,'skip_reason'), score.skip_reason=string(r.skip_reason); end
    recordJson(fullfile(folder,'score.json'),score); return;
end
score.termination=string(r.termination.logical_reason);
score.truth_isolated=logical(r.meta.truth_isolation_wiring_verified);
assert(score.truth_isolated,'Feedback wiring did not isolate truth.');
score.complete=score.termination=="PATH_END_REACHED";
[t,ix]=unique(double(r.logs.controller.t(:)),'last');
diag=double(r.logs.controller.values(ix,:));
scored=t<=r.termination.logical_time_s+1e-8 & diag(:,11)>.5;
valid=scored & diag(:,5)>.5;
if any(valid)
    score.measured_cm=100*sqrt(mean(diag(valid,1).^2)); score.ticks=sum(valid);
    score.observer_ok=all(valid(scored)) && all(diag(scored,10)<.5) && all(isfinite(diag(valid,1)));
end
if strcmp(c.arm,'RL') && any(valid)
    [pt,pi]=unique(double(r.logs.policy_trace.t(:)),'last'); assert(isequal(pt,t),'Policy clock mismatch.');
    trace=double(r.logs.policy_trace.values(pi,:)); trace=trace(valid,:);
    expected=min(max(trace(:,8)*p.cfg.action_upper_rad+trace(:,13)*p.cfg.action_step_rad, ...
        p.cfg.action_lower_rad),p.cfg.action_upper_rad);
    score.publication_error_rad=max(abs(expected-trace(:,14)));
    assert(score.publication_error_rad<1e-7 && max(abs(trace(:,14)-diag(valid,13)))<1e-8);
    if strcmp(c.phase,'calibrate')
        writematrix(trace(:,1:12),fullfile(folder,'observations.csv'));
    end
    writematrix([t(valid),diag(valid,1:2),trace(:,13:14)],fullfile(folder,'measured_trace.csv'));
end
if ismember(string(c.phase),["regression","blind"])
    label="RL"; if strcmp(c.arm,'FG'), label="A"; end
    audit=unified_analyze(r,d,label,elapsed,1,folder,[]);
    score.full_cm=100*audit.full_rmse_m; score.heading_deg=audit.heading_rmse_deg;
    score.peak_cm=100*audit.peak_m; score.fault=audit.fault_count; score.fallback=audit.fallback_count;
    score.violations=audit.command_angle_violations+audit.command_rate_violations+ ...
        audit.physical_angle_violations+audit.physical_rate_violations;
    score.command_tv_deg_s=audit.command_tv_deg_s; score.outcome=audit.outcome;
    score.safe=logical(audit.operational_pass) && score.truth_isolated;
    if strcmp(c.arm,'FG'), score.fixed_wiring=pm1_meta(r); end
end
recordJson(fullfile(folder,'score.json'),score);
end

function [override,loadId,variant,rho,payload]=plantInputs(condition)
payload=0; rho=1.1; variant=[]; loadId="empty";
if condition=="P1B", rho=.94; end
override=struct('rhoCalpha',rho);
if condition=="P2"
    payload=2300; raw=init_pfcs18_params(); raw.plant.Calpha0=rho*raw.plant.Calpha0;
    [~,audit]=fixed_mpc_initial_parameter_snapshot(raw);
    assert(strcmp(audit.sha256,'df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f'));
    variant=plant_fixed_parameter_mismatch(raw,payload); override=struct(); loadId="variant";
end
end

function [ctx,sh]=fixedOptions(w,v,condition,pe)
id="gentle_tracking";
if v<=1.25
    w.qEy=sqrt(2)*w.qEy; w.qEpsi=sqrt(2)*w.qEpsi; w.rDu=w.rDu/sqrt(2); id="gentle_tracking_g2";
end
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',id, ...
    'phase',"NOMINAL_CANDIDATE",'weights',w);
sh=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second", ...
    'mpc_actuator_parameters',struct('wn',pe.wn,'zeta',pe.zeta,'offset_deg',0), ...
    'mpc_reference_model',"steady_state_blend");
if condition=="P1B", sh.controller_calpha_scale=1.1/.94; end
end

function y=has(a,k)
if istable(a), y=ismember(k,a.Properties.VariableNames); else, y=isfield(a,k); end
end

function recordJson(file,value)
tmp=[file '.writing'];
fid=fopen(tmp,'w'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(value)); clear cleanup;
movefile(tmp,file);
end

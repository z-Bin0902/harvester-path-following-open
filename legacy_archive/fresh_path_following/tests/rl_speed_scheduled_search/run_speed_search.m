function run_speed_search(jobFile)
% Run a declared batch using the frozen independent controller and Plant-Known.
job=jsondecode(fileread(jobFile));
root=char(job.root); out=char(job.out);
recordJson(fullfile(pwd,'matlab_entered.json'),struct('entered',true));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','rl_plant_mismatch_pm1'));
z=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
original=z.policy;
assert(~original.UseExplorationPolicy && original.cfg.Ts==.2 && original.cfg.scale.vx_m_s==2);
models=struct('A',buildPolicy(original,"A"),'B',buildPolicy(original,"B"));
switch string(job.mode)
    case "check"
        result=checkPolicy(original,models);
        recordJson(fullfile(out,'check.json'),result);
        return
    case "lock"
        for arm=["A","B"]
            delta=job.heads.(arm);
            expected=withDelta(models.(arm),delta);
            name=fullfile(out,"candidate_"+arm+".mat");
            if ~isfile(name)
                policy=expected; actor=policy.actor; %#ok<NASGU>
                tmp=name+".partial.mat";
                save(tmp,'arm','delta','policy','actor','-v7.3');
                movefile(tmp,name);
            end
            verifyLocked(name,arm,delta,expected);
        end
        return
    case "cases"
        assert(startsWith(string(pwd)+filesep,string(out)+filesep), ...
            'Simulink batch working directory must be under its result directory.');
        Simulink.fileGenControl('set','CacheFolder',fullfile(pwd,'cache'), ...
            'CodeGenFolder',fullfile(pwd,'codegen'),'createDir',true,'keepPreviousPath',false);
    otherwise
        error('Unexpected job mode: %s',job.mode);
end
C=c1_scenes(root);
peff=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024', ...
    'peff_attempt_01','peff_summary.json')));
for n=1:numel(job.cases)
    if iscell(job.cases), c=job.cases{n}; else, c=job.cases(n); end
    arm=string(c.arm); phase=string(c.phase);
    assert(ismember(arm,["A","B","FG"]) && ismember(phase,["train","dev","blind"]));
    folder=fullfile(out,'runs',char(c.id));
    if ~isfolder(folder), mkdir(folder); end
    declaration=fullfile(folder,'declaration.json');
    if isfile(declaration)
        assert(isequaln(jsondecode(fileread(declaration)),c),'Case declaration changed.');
    else
        recordJson(declaration,c);
    end
    if isfile(fullfile(folder,'score.json')), continue; end
    policy=original;
    if arm~="FG"
        assert(isfield(c,'delta') && numel(c.delta)==65);
        policy=withDelta(models.(arm),c.delta);
        if phase=="blind"
            policy=verifyLocked(fullfile(out,"candidate_"+arm+".mat"),arm,c.delta,policy);
        end
    end
    try
        oneCase(c,policy,C,peff.P_eff,folder);
    catch ME
        result=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
            'detail',string(getReport(ME,'extended','hyperlinks','off')));
        recordJson(fullfile(folder,sprintf('error_%s.json',char(datetime('now', ...
            'Format','yyyyMMdd_HHmmss_SSS')))),result);
        rethrow(ME);
    end
    fprintf('CASE %s complete\n',c.id);
end
end

function p=buildPolicy(p,arm)
% Preserve every frozen layer. All changes during search target `correction`.
net=disconnectLayers(p.actor,"output","normalized_increment");
net=addLayers(net,fullyConnectedLayer(1,'Name','correction', ...
    'Weights',zeros(1,64,'single'),'Bias',single(0)));
net=addLayers(net,additionLayer(2,'Name','corrected_logit'));
net=connectLayers(net,"relu2","correction");
net=connectLayers(net,"output","corrected_logit/in1");
if arm=="B"
    % obs(3) is measured vx divided by 2 m/s. Gate = tanh((vx-1.55)/.25).
    weights=zeros(1,12,'single'); weights(3)=single(p.cfg.scale.vx_m_s/.25);
    gate=[fullyConnectedLayer(1,'Name','speed_affine', ...
              'Weights',weights,'Bias',single(-1.55/.25), ...
              'WeightLearnRateFactor',0,'BiasLearnRateFactor',0)
          tanhLayer('Name','speed_gate')];
    net=addLayers(net,gate);
    net=addLayers(net,multiplicationLayer(2,'Name','scaled_correction'));
    net=connectLayers(net,"input","speed_affine");
    net=connectLayers(net,"speed_gate","scaled_correction/in1");
    net=connectLayers(net,"correction","scaled_correction/in2");
    net=connectLayers(net,"scaled_correction","corrected_logit/in2");
else
    net=connectLayers(net,"correction","corrected_logit/in2");
end
net=connectLayers(net,"corrected_logit","normalized_increment");
net=initialize(net);
verifyParameters(p.actor.Learnables,net.Learnables);
assert(isequal(string(net.InputNames),"input") && isequal(string(net.OutputNames),"normalized_increment"));
p.actor=net;
end

function p=withDelta(p,delta)
validateattributes(delta,{'numeric'},{'real','vector','numel',65,'finite'});
t=p.actor.Learnables;
wi=t.Layer=="correction" & t.Parameter=="Weights";
bi=t.Layer=="correction" & t.Parameter=="Bias";
assert(nnz(wi)==1 && nnz(bi)==1);
p.actor.Learnables.Value{wi}=dlarray(reshape(single(delta(1:64)),1,64));
p.actor.Learnables.Value{bi}=dlarray(single(delta(65)));
end

function verifyParameters(reference,values)
for k=1:height(reference)
    row=values.Layer==reference.Layer(k) & values.Parameter==reference.Parameter(k);
    assert(nnz(row)==1 && isequal(reference.Value{k},values.Value{row}), ...
        'A protected network parameter differs.');
end
end

function policy=verifyLocked(file,arm,delta,expected)
saved=load(file,'arm','delta','policy');
assert(string(saved.arm)==arm && isequal(single(saved.delta(:)),single(delta(:))));
policy=saved.policy;
assert(isequal(policy.cfg,expected.cfg) && ~policy.UseExplorationPolicy);
assert(isequal(policy.actor.Connections,expected.actor.Connections));
assert(height(expected.actor.Learnables)==height(policy.actor.Learnables));
verifyParameters(expected.actor.Learnables,policy.actor.Learnables);
end

function audit=checkPolicy(original,models)
% Deterministic, noise-free test inputs over all four speeds and the transition.
speeds=single([0 .8 1 1.25 1.45 1.55 1.65 2 2.1]);
n=24*numel(speeds);
x=single(reshape(sin((1:12*n)*.317),12,n));
x(:,1:numel(speeds))=0;
x(3,:)=repmat(speeds,1,24)/single(original.cfg.scale.vx_m_s);
X=dlarray(x,'CB');
actions=extractdata(predict(original.actor,X));
[base,features]=predict(original.actor,X,'Outputs',["output","relu2"]);
base=double(extractdata(base)); features=double(extractdata(features));
delta=[single(.002*cos(1:64)),single(.08)];
shift=double(delta(1:64))*features + double(delta(end));
gate=tanh((double(x(3,:))*original.cfg.scale.vx_m_s-1.55)/.25);
assert(all(gate(x(3,:)*2<1.4)<0) && all(gate(x(3,:)*2>1.7)>0));
audit=struct('passed',false,'inputs',n,'source_policy',"M-s04",'trainable_parameters_per_arm',65, ...
    'gate_midpoint_mps',1.55,'gate_width_mps',.25,'source_sample_time_s',original.cfg.Ts);
for arm=["A","B"]
    p=models.(arm);
    actual=extractdata(predict(p.actor,X));
    zeroDiff=max(abs(double(actual)-double(actions)),[],'all');
    assert(zeroDiff<=2e-6,'Initial normalized increments differ from M-s04.');
    p=withDelta(p,delta);
    verifyParameters(original.actor.Learnables,p.actor.Learnables);
    actual=double(extractdata(predict(p.actor,X)));
    if arm=="B", expected=tanh(base+gate.*shift); else, expected=tanh(base+shift); end
    diff=max(abs(actual-expected),[],'all');
    assert(diff<=2e-6 && all(abs(actual)<=1,'all'),'Residual policy replay failed.');
    audit.(arm)=struct('zero_max_action_difference',zeroDiff, ...
        'zero_max_command_difference_rad',zeroDiff*original.cfg.action_step_rad, ...
        'nonzero_formula_max_action_difference',diff);
end
audit.passed=true;
end

function oneCase(c,p,C,pe,folder)
s=c.scene; d=C.scenes{double(s.template)}; a=d.row;
opts=struct('radius',s.radius,'arcAngle',deg2rad(s.angle),'insert',s.insert, ...
    'leadIn',s.lead,'leadOut',s.tail,'length',s.line,'rowSpacing',3,'transitionLength',3);
d.path=reference_path_library(string(s.path),opts);
if isfield(d.path,'characterizationId'), d.path.characterizationId=string(s.id); end
a.scenario_order=s.order; a.path_id=string(s.id); a.random_seed=s.seed; a.speed_mps=s.speed;
a.requested_duration_s=d.path.totalLength/a.speed_mps+30;
if has(a,'path_total_length_m'), a.path_total_length_m=d.path.totalLength; end
if has(a,'path_segment_count'), a.path_segment_count=d.path.nSegments; end
d.row=a; init=struct('s',2,'ey',s.ey,'ePsi',deg2rad(s.psi));
[override,loadId,variant,rho,payload]=plantInputs(string(s.condition));
ctx=struct('wall_clock_limit_s',560,'plant_solver',"ode15s",'controller_interface',"ORIGINAL", ...
    'study_purpose',"RL_SPEED_SCHEDULED_SEARCH_20261124",'training_exploration',false);
rawFile=fullfile(folder,'rollout.mat');
if isfile(rawFile)
    saved=load(rawFile,'r','elapsed'); r=saved.r; elapsed=saved.elapsed;
else
    marker=fullfile(folder,'started.json');
    assert(~isfile(marker),'Started case lacks a durable rollout. Its execution cannot be repeated.');
    recordJson(marker,struct('id',c.id,'start_utc',string(datetime('now','TimeZone','UTC'))));
    t0=tic;
    if ~strcmp(c.arm,'FG')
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
    'safe',false,'fault',NaN,'fallback',NaN,'violations',NaN,'full_cm',NaN, ...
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
if strcmp(c.arm,'FG') && any(valid)
    writematrix([t(valid),diag(valid,1:2)],fullfile(folder,'measured_trace.csv'));
end
if ~strcmp(c.arm,'FG') && any(valid)
    [pt,pi]=unique(double(r.logs.policy_trace.t(:)),'last'); assert(isequal(pt,t),'Policy clock mismatch.');
    trace=double(r.logs.policy_trace.values(pi,:)); trace=trace(valid,:);
    expected=min(max(trace(:,8)*p.cfg.action_upper_rad+trace(:,13)*p.cfg.action_step_rad, ...
        p.cfg.action_lower_rad),p.cfg.action_upper_rad);
    score.publication_error_rad=max(abs(expected-trace(:,14)));
    assert(score.publication_error_rad<1e-7 && max(abs(trace(:,14)-diag(valid,13)))<1e-8);
    writematrix([t(valid),diag(valid,1:2),trace(:,13:14)],fullfile(folder,'measured_trace.csv'));
end
if ismember(string(c.phase),["dev","blind"])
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

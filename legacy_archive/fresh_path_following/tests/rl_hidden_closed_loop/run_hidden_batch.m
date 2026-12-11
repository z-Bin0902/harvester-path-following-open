function run_hidden_batch(jobFile)
% Evaluate M-s04 or a registered hidden2/output policy on the frozen Plant-Known.
job=jsondecode(fileread(jobFile));
root=char(job.root); out=char(job.out);
recordJson(fullfile(pwd,'matlab_entered.json'),struct('entered',true));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','mpc_confirm_c1'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','frozen_fusion_evidence'),fullfile(root,'tests','rl_plant_mismatch_pm1'));
z=load(fullfile(root,'results','rl_bc_coverage_r4_20261112','bc_M_s04','bc_policy.mat'),'policy');
original=z.policy;
assert(~original.UseExplorationPolicy && original.cfg.Ts==.2 && original.cfg.scale.vx_m_s==2);
switch string(job.mode)
    case "check"
        audit=checkPolicy(original);
        recordJson(fullfile(out,'check.json'),audit);
        return
    case "lock"
        expected=withWeights(original,jsondecode(fileread(job.weight_file)));
        dest=fullfile(out,'candidate.mat');
        if ~isfile(dest)
            policy=expected;
            actor=policy.actor;
            partial=fullfile(out,'candidate.partial.mat');
            save(partial,'policy','actor','-v7.3');
            movefile(partial,dest);
        end
        verifyLocked(dest,expected);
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
    assert(ismember(arm,["M04","RL","FG"]) && ismember(phase,["baseline","train","dev","blind"]));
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
    if arm=="RL"
        policy=withWeights(original,jsondecode(fileread(c.weight_file)));
        if phase=="blind"
            policy=verifyLocked(fullfile(out,'candidate.mat'),policy);
        end
    end
    try
        oneCase(c,policy,C,peff.P_eff,folder);
    catch ME
        result=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
            'detail',string(getReport(ME,'extended','hyperlinks','off')));
        errorFile=sprintf('error_%s.json',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
        recordJson(fullfile(folder,errorFile),result);
        % Preserve a failed physical attempt even when Simulink returns no logs.
        % A programming/IO error or an interrupted write still stops the batch.
        if isSolverNonconvergence(result) && isfile(fullfile(folder,'started.json')) ...
                && ~isfile(fullfile(folder,'rollout.mat')) && ~isfile(fullfile(folder,'rollout.partial.mat'))
            s=c.scene;
            score=struct('id',string(c.id),'phase',phase,'arm',arm,'scene',string(s.id), ...
                'condition',string(s.condition),'path',string(s.path),'speed_mps',double(s.speed), ...
                'complete',false,'observer_ok',false,'truth_isolated',false, ...
                'truth_isolation_status',"UNKNOWN_NO_ROLLOUT",'ticks',0,'segment_ticks',0, ...
                'safe',false,'fault',NaN,'fallback',NaN,'violations',NaN, ...
                'measured_cm',NaN,'segment_cm',NaN,'full_cm',NaN,'wall_s',NaN, ...
                'termination',"SOLVER_NONCONVERGENCE",'runner_status',"FAILED", ...
                'recoverable_solver_failure',true,'exploration_sigma',double(c.sigma), ...
                'error_identifier',result.identifier,'error_message',result.message, ...
                'error_detail_file',string(errorFile));
            if phase=="train", score.explore_seed=c.explore_seed; end
            recordJson(fullfile(folder,'score.json'),score);
            fprintf('CASE %s recorded solver nonconvergence; no returned rollout.\n',c.id);
            continue
        end
        rethrow(ME);
    end
    fprintf('CASE %s complete\n',c.id);
end
end

function yes=isSolverNonconvergence(exception)
detail=lower(regexprep(exception.detail,'\s+',' '));
yes=exception.identifier=="Simulink:Solver:Error" && contains(detail,'hmin') && ...
    (contains(detail,'nonlinear iteration is not converging') || ...
     (contains(detail,'非线性迭代') && ...
        (contains(detail,'无法收敛') || contains(detail,'不收敛'))));
end

function p=withWeights(p,w)
% Values are absolute layer weights and use MATLAB's [output,input] matrix layout.
validateattributes(w.w2,{'numeric'},{'size',[64,64],'real','finite'});
validateattributes(w.b2,{'numeric'},{'vector','numel',64,'real','finite'});
validateattributes(w.w3,{'numeric'},{'vector','numel',64,'real','finite'});
validateattributes(w.b3,{'numeric'},{'scalar','real','finite'});
net=p.actor;
t=net.Learnables;
layers=["hidden2","hidden2","output","output"];
params=["Weights","Bias","Weights","Bias"];
weights={single(w.w2),single(w.b2(:)),reshape(single(w.w3),1,64),single(w.b3)};
for i=1:numel(layers)
    ix=t.Layer==layers(i) & t.Parameter==params(i);
    assert(nnz(ix)==1 && isequal(size(t.Value{ix}),size(weights{i})));
    net.Learnables.Value{ix}=dlarray(weights{i});
end
p.actor=net;
end

function w=sourceWeights(actor)
t=actor.Learnables;
w=struct('w2',extractdata(t.Value{t.Layer=="hidden2" & t.Parameter=="Weights"}), ...
    'b2',extractdata(t.Value{t.Layer=="hidden2" & t.Parameter=="Bias"}), ...
    'w3',extractdata(t.Value{t.Layer=="output" & t.Parameter=="Weights"}), ...
    'b3',extractdata(t.Value{t.Layer=="output" & t.Parameter=="Bias"}));
end

function policy=verifyLocked(dest,expected)
saved=load(dest,'policy');
policy=saved.policy;
assert(isequal(policy.cfg,expected.cfg) && ~policy.UseExplorationPolicy);
assert(isequal(policy.actor.Connections,expected.actor.Connections));
assert(isequal(policy.actor.Learnables,expected.actor.Learnables),'Candidate parameters differ.');
end

function audit=checkPolicy(original)
x=single(reshape(sin((1:12*216)*.317),12,216));
x(3,:)=repmat(single([0,.8,1,1.25,1.45,1.55,1.65,2,2.1])/2,1,24);
X=dlarray(x,'CB');
orig=extractdata(predict(original.actor,X));
w=sourceWeights(original.actor);
replica=withWeights(original,w);
assert(isequal(replica.actor.Learnables,original.actor.Learnables));
assert(isequal(orig,extractdata(predict(replica.actor,X))),'M-s04 identical-weight replay failed.');
w.w2=w.w2+single(.003*reshape(cos(1:4096),64,64));
w.b2=w.b2+single(.002*sin((1:64)'));
w.w3=w.w3+single(.004*cos(1:64)); w.b3=w.b3+single(.003);
test=withWeights(original,w);
t=original.actor.Learnables; u=test.actor.Learnables;
fixed=t.Layer=="hidden1"; assert(nnz(fixed)==2 && height(t)==6);
assert(isequal(t(fixed,:),u(fixed,:)));
h1=double(extractdata(predict(original.actor,X,'Outputs','relu1')));
h2=max(0,double(w.w2)*h1+double(w.b2));
pred=tanh(double(w.w3)*h2+double(w.b3));
actual=double(extractdata(predict(test.actor,X)));
err=max(abs(actual-pred),[],'all');
assert(err<2e-6 && max(abs(actual-double(orig)),[],'all')>1e-6);
audit=struct('passed',true,'source_policy',"M-s04",'inputs',size(x,2), ...
    'trainable_parameters',numel(w.w2)+numel(w.b2)+numel(w.w3)+1, ...
    'first_layer_unchanged',true,'zero_max_action_difference',0, ...
    'nonzero_formula_max_action_difference',err,'sample_time_s',original.cfg.Ts, ...
    'command_limit_rad',original.cfg.action_upper_rad,'action_step_rad',original.cfg.action_step_rad);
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
    'study_purpose',"RL_HIDDEN_CLOSED_LOOP",'training_exploration',false);
sigma=0;
if isfield(c,'sigma'), sigma=double(c.sigma); end
validateattributes(sigma,{'double'},{'scalar','real','nonnegative','finite'});
if sigma>0
    assert(strcmp(c.phase,'train') && strcmp(c.arm,'RL') && ...
        ismember(string(s.condition),["K0","P1B"]) && isempty(variant), ...
        'Action exploration requires an approved K0 or P1B training case.');
    validateattributes(c.explore_seed,{'numeric'},{'scalar','integer','nonnegative','<=',2^32-1});
    ctx.training_exploration=true;
    p.cfg.learn.exploration_noise=sigma;
end
rawFile=fullfile(folder,'rollout.mat');
if isfile(rawFile)
    saved=load(rawFile,'r','elapsed'); r=saved.r; elapsed=saved.elapsed;
else
    marker=fullfile(folder,'started.json');
    assert(~isfile(marker),'Started case lacks a durable rollout. Its execution cannot be repeated.');
    recordJson(marker,struct('id',c.id,'start_utc',string(datetime('now','TimeZone','UTC'))));
    t0=tic;
    if ~strcmp(c.arm,'FG')
        % sensor_sfun builds a separate private RandStream from a.random_seed.
        if ctx.training_exploration
            priorStream=rng;
            restoreStream=onCleanup(@()rng(priorStream));
            rng(double(c.explore_seed),'twister');
        end
        r=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            init,a.requested_duration_s,p,override,ctx,variant);
        if ctx.training_exploration, clear restoreStream; end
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
    'segment_cm',NaN,'segment_ticks',0,'safe',false,'fault',NaN,'fallback',NaN,'violations',NaN,'full_cm',NaN, ...
    'observer_ok',false,'ticks',0,'truth_isolated',false,'termination',"UNAVAILABLE",'runner_status',"");
score.exploration_sigma=sigma;
if sigma>0, score.explore_seed=c.explore_seed; end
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
if any(valid)
    m=diag(valid,:); knots=find(abs(m(:,4))>1e-8);
    if ~isempty(knots)
        segment=m(knots(1):knots(end),1);
        score.segment_ticks=numel(segment);
        score.segment_cm=100*sqrt(mean(segment.^2));
    end
    writematrix([t(valid),m(:,[1,2,4,13])],fullfile(folder,'measured_trace.csv'));
end
if ~strcmp(c.arm,'FG') && any(valid)
    [pt,pi]=unique(double(r.logs.policy_trace.t(:)),'last'); assert(isequal(pt,t),'Policy clock mismatch.');
    trace=double(r.logs.policy_trace.values(pi,:)); trace=trace(valid,:);
    expected=min(max(trace(:,8)*p.cfg.action_upper_rad+trace(:,13)*p.cfg.action_step_rad, ...
        p.cfg.action_lower_rad),p.cfg.action_upper_rad);
    score.publication_error_rad=max(abs(expected-trace(:,14)));
    assert(score.publication_error_rad<1e-7 && max(abs(trace(:,14)-diag(valid,13)))<1e-8);
    writematrix([t(valid),trace(:,1:14)],fullfile(folder,'features.csv'));
end
if ismember(string(c.phase),["baseline","dev","blind"])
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

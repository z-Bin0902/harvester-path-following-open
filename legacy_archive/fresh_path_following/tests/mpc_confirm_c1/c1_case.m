function summary=c1_case(root,res,caseDir,arm,mismatch,n)
%C1_CASE One reserved, non-retriable trajectory of docs/MPC_CONFIRM_C1_PROTOCOL.md.
% Arms F, FG, MP5H, MPG exactly as in M1, on the C1 scene n (1..16) with initial errors s 2 m, ey -0.3 m,
% heading +5 deg; FG and MPG only at <= 1.25 m/s. REGFG / REGMPG rerun M1 cases on the unified scene n with
% the M1 initial errors and must reproduce the M1 records.
root=char(root); res=char(res); caseDir=char(caseDir); arm=string(arm); mismatch=string(mismatch);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
assert(ismember(arm,["F","FG","MP5H","MPG","REGFG","REGMPG"]),'PFCS:C1:Arm','Unknown arm %s.',arm);
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:C1:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',arm,'mismatch',mismatch,'scene',n,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('arm',arm,'mismatch',mismatch,'scene',n,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
regression=startsWith(arm,"REG"); base=erase(arm,"REG");
fixedArm=ismember(base,["F","FG"]); stiff=ismember(base,["FG","MPG"]);
r=[]; d=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness);
try
    P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
    levels=struct('K0',[1 pe.wn pe.zeta 0],'K1',[.6 pe.wn pe.zeta 0],'K2',[1 1.5 .9 0], ...
        'K3',[1 pe.wn pe.zeta 1.5],'K4',[.6 1.5 .9 1.5]);
    if regression
        S=unified_scenes(root); d=S.scenes{n}; init=struct('s',2,'ey',.4,'ePsi',0); weights=S.weights;
    else
        C=c1_scenes(root); d=C.scenes{n}; init=C.initial_errors; weights=C.unified.weights;
    end
    a=d.row; summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    if stiff, assert(a.speed_mps<=1.25+1e-12,'PFCS:C1:Speed','Stiffened arms run only at <= 1.25 m/s.'); end
    w=weights; candidate="gentle_tracking";
    if base=="FG"
        w.qEy=sqrt(2)*w.qEy; w.qEpsi=sqrt(2)*w.qEpsi; w.rDu=w.rDu/sqrt(2); candidate="gentle_tracking_g2";
    end
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',candidate, ...
        'phase',"NOMINAL_CANDIDATE",'weights',w);
    v=levels.(char(mismatch)); q=struct('wn',v(2),'zeta',v(3),'offset_deg',v(4));
    if fixedArm
        shadow=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second");
    else
        shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
            'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
            'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
            'published_state',"estimate");
        shadow.mpc_actuator_model="second"; shadow.actuator_identification=true; shadow.mpc_actuator_source="mhe";
        shadow.actuator_identification_gate="burst_hybrid";
    end
    shadow.mpc_actuator_parameters=q; shadow.mpc_reference_model="steady_state_blend";
    if v(1)~=1, shadow.controller_calpha_scale=v(1); end
    if base=="MPG", shadow.mpc_weight_schedule=struct('mode',"constant",'gain',2); end
    declaration=struct('arm',arm,'mismatch',mismatch,'scene_row',a,'path_id',string(a.path_id), ...
        'initial_errors',init,'shadow',shadow,'run_context',ctx,'conclusion_allowed',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
    watch=tic; fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        init,struct('rhoCalpha',1.1),a.requested_duration_s,ctx,shadow,[]);
    elapsed=toc(watch);
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','d','exception','elapsed','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:C1:TruthIsolation','Truth isolation failed.');
    semantic="D"; if fixedArm, semantic="A"; end
    s=unified_analyze(r,d,semantic,elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.arm=arm; summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
if fixedArm
    if isfield(r.meta,'controller_summary') && isfield(r.meta.controller_summary,'weights')
        summary.weights=r.meta.controller_summary.weights;
    end
else
    % MPC per-tick solve time (controller diagnostic field 8) over enabled ticks.
    c=r.logs.controller.values; on=c(:,11)>.5; st=c(on,8);
    summary.mpc_solve=struct('p95_s',prctile(st,95),'max_s',max(st),'ticks',numel(st));
    if isfield(r.meta,'weight_schedule_options'), summary.weight_schedule=r.meta.weight_schedule_options; end
end
if regression
    m1=fullfile(root,'results','mpc_firm_m1_20261027','matrix',sprintf('%s_%s_s%02d',lower(base),lower(mismatch),n));
    z=load(fullfile(m1,'run.mat'),'r'); o=z.r;
    if fixedArm
        pairs={'truth',o.logs.truth.values,r.logs.truth.values;'applied',o.logs.applied.values,r.logs.applied.values; ...
            'controller_ey',o.logs.controller.values(:,1),r.logs.controller.values(:,1)};
    else
        keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
        pairs={'truth',o.logs.truth.values,r.logs.truth.values;'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
            'applied',o.logs.applied.values,r.logs.applied.values;'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
            'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
    end
    cmp=struct(); ok=true;
    for k=1:size(pairs,1), dmax=maxDiff(pairs{k,2},pairs{k,3}); cmp.([pairs{k,1} '_max_abs_difference'])=dmax; ok=ok && dmax<=1e-9; end
    cmp.passed=ok; summary.regression=cmp; summary.passed=ok && summary.analysis_status=="COMPLETED";
else
    summary.passed=summary.analysis_status=="COMPLETED";
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function d=maxDiff(a,b)
if ~isequal(size(a),size(b)), d=Inf; return; end
e=abs(a-b); e(a==b | (isnan(a)&isnan(b)))=0;
if any(isnan(e(:))), d=Inf; elseif isempty(e), d=0; else, d=max(e(:)); end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:C1:Overwrite','Refusing to overwrite %s.',file);
fid=fopen(file,'w'); assert(fid>=0,'Unable to create %s',file);
clean=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end

function value=utcNow()
value=string(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end

function resetHarness()
try
    fixed_mpc_scenario_runner("reset");
catch
end
end

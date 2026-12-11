function summary=stage5r_case(root,res,caseDir,arm,mismatch,n)
%STAGE5R_CASE One reserved, non-retriable trajectory of docs/MHE_ACTUATOR_STAGE5R_PROTOCOL.md.
% Arm MP = stage-4 MP (rate_rms_static gate; regression against the stage-4
% record); arm MP5R = identical except actuator_identification_gate "burst_robust".
% Matrix platform, empty load, unified scene n, controller-side level K0..K4.
root=char(root); res=char(res); caseDir=char(caseDir); arm=string(arm); mismatch=string(mismatch);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
assert(ismember(arm,["MP","MP5R"]),'PFCS:Stage5R:Arm','Unknown arm %s.',arm);
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:Stage5R:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',arm,'mismatch',mismatch,'scene',n,'started_utc',utcNow(),'retry_allowed',false));
stage4=fullfile(root,'results','mhe_actuator_stage4_20261025','matrix');
summary=struct('arm',arm,'mismatch',mismatch,'scene',n,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness);
try
    P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
    levels=struct('K0',[1 pe.wn pe.zeta 0],'K1',[.6 pe.wn pe.zeta 0],'K2',[1 1.5 .9 0], ...
        'K3',[1 pe.wn pe.zeta 1.5],'K4',[.6 1.5 .9 1.5]);
    S=unified_scenes(root); d=S.scenes{n}; a=d.row;
    summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
        'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
    shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    v=levels.(char(mismatch)); q=struct('wn',v(2),'zeta',v(3),'offset_deg',v(4));
    shadow.mpc_actuator_model="second"; shadow.actuator_identification=true; shadow.mpc_actuator_source="mhe";
    shadow.actuator_identification_gate="rate_rms_static";
    if arm=="MP5R", shadow.actuator_identification_gate="burst_robust"; end
    shadow.mpc_actuator_parameters=q; shadow.mpc_reference_model="steady_state_blend";
    if v(1)~=1, shadow.controller_calpha_scale=v(1); end
    declaration=struct('arm',arm,'mismatch',mismatch,'scene_row',a,'shadow',shadow,'conclusion_allowed',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
    watch=tic; fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',1.1),a.requested_duration_s,ctx,shadow,[]);
    elapsed=toc(watch);
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','exception','elapsed','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:Stage5R:TruthIsolation','Truth isolation failed.');
    s=unified_analyze(r,S.scenes{n},"D",elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.arm=arm; summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
e=r.logs.mhe.actuator.named; t=r.logs.mhe.actuator.t;
writematrix([t(:),e.valid,e.wn,e.zeta,rad2deg(e.offset),e.updates],fullfile(caseDir,'actuator_estimate.csv'));
summary.identification=struct('updates',e.updates(end),'final_wn',e.wn(end),'final_zeta',e.zeta(end), ...
    'final_offset_deg',rad2deg(e.offset(end)),'first_valid_t',firstOr(t(e.valid>.5)));
if arm=="MP"
    z=load(fullfile(stage4,sprintf('mp_%s_s%02d',lower(mismatch),n),'run.mat'),'r'); o=z.r;
    keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
    pairs={'truth',o.logs.truth.values,r.logs.truth.values;'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
        'applied',o.logs.applied.values,r.logs.applied.values;'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
        'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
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

function v=firstOr(x)
if isempty(x), v=NaN; else, v=x(1); end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:Stage5R:Overwrite','Refusing to overwrite %s.',file);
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

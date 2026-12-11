function summary=c4_case(root,policyFile,caseDir,n,variant,ey,ePsiDeg)
%C4_CASE One reserved, non-retriable closed-loop run of the fixed R1 BC Actor (docs/RL_CRITIC_DATA_C4_PROTOCOL.md).
% Unified scene n from s = 2 m with initial errors ey [m] and ePsiDeg [deg] (variant index 1..15). Same RL runner
% call as R1 r1_case (ode15s, ORIGINAL interface, no exploration). Saves the run, its causal transitions (with the
% measured remaining path) and the RL-U analysis (Truth in Analysis only).
root=char(root); caseDir=char(caseDir);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','mpc_confirm_c1'));
assert(strcmp(which('rl_td3_scenario_runner'),fullfile(root,'src','rl_td3_scenario_runner.m')));
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:C4:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('scene',n,'variant',variant,'ey_m',ey,'epsi_deg',ePsiDeg,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('scene_set',"unified",'scene',n,'variant',variant,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; d=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    z=load(char(policyFile),'policy'); policy=z.policy;
    S=unified_scenes(root); d=S.scenes{n};
    init=struct('s',2,'ey',ey,'ePsi',deg2rad(ePsiDeg));
    a=d.row; summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps; summary.initial=init;
    rctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',560,'controller_interface',"ORIGINAL", ...
        'study_purpose',"RL_CRITIC_DATA_C4_20261105",'training_exploration',false);
    save(fullfile(caseDir,'predeclared.mat'),'init','rctx','-v7.3');
    watch=tic;
    r=rl_td3_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        init,a.requested_duration_s,policy,struct('rhoCalpha',1.1),rctx,[]);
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
summary.termination=string(r.termination.logical_reason);
try
    tr=rl_td3_preview_transitions(r,z.policy.cfg,false);
    [t,idx]=unique(double(r.logs.controller.t(:)),'last'); c=double(r.logs.controller.values(idx,:));
    valid=c(:,11)>0.5 & c(:,5)>0.5 & c(:,10)<0.5;
    k=find(valid(1:end-1) & t(2:end)<=r.termination.logical_time_s+1e-8 & abs(diff(t)-z.policy.cfg.Ts)<1e-8).';
    tr.remaining=single(max(r.path.totalLength-c(k,3),0)).'; tr.next_remaining=single(max(r.path.totalLength-c(k+1,3),0)).';
    assert(numel(tr.remaining)==size(tr.obs,2),'PFCS:C4:Remaining','Remaining-path alignment failed.');
    tr.complete=any(tr.done) && tr.done(end) && sum(tr.done)==1;
    save(fullfile(caseDir,'transitions.mat'),'tr','-v7.3');
    summary.transitions=size(tr.obs,2); summary.complete=tr.complete;
catch ME
    summary.transition_exception=string(ME.message);
end
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:C4:TruthIsolation','Truth isolation failed.');
    s=unified_analyze(r,d,"RL",elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
summary.passed=summary.analysis_status=="COMPLETED";
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(rmfield(summary,intersect(fieldnames(summary),{'extra','mhe','scoring','initial'}))));
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:C4:Overwrite','Refusing to overwrite %s.',file);
fid=fopen(file,'w'); assert(fid>=0,'Unable to create %s',file);
clean=onCleanup(@()fclose(fid)); fprintf(fid,'%s\n',jsonencode(value,PrettyPrint=true));
end

function value=utcNow()
value=string(datetime('now','TimeZone','UTC','Format',"yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
end

function resetHarness()
try
    bdclose('all');
catch
end
end

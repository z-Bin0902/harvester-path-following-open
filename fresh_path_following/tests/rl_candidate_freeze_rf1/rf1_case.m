function summary=rf1_case(root,policyFile,caseDir,sceneSet,n,variant)
%RF1_CASE One reserved, non-retriable closed-loop run for docs/RL_CANDIDATE_FREEZE_RF1_PROTOCOL.md; copy of r6_case.
% policyFile "ADOPTED" runs the 2026-09-15 adopted RL (fusion_shared_rl_scenario_runner('configuration'), which checks the
% actor SHA-256 itself) under the same runner call as the BC Actors; any other value is a BC policy file.
% sceneSet "c1": C1 scene n with the C1 initial errors (variant ignored); "unified": unified scene n with initial
% variant 1..4. Same RL runner call as RL-U (ode15s, ORIGINAL interface, no exploration). Saves the run, its
% causal transitions (with the measured remaining path) and the C1/RL-U analysis (Truth in Analysis only).
root=char(root); caseDir=char(caseDir); sceneSet=string(sceneSet);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'),fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','rl_bc_turnin_r5'),fullfile(root,'tests','rl_bc_select_r6'),fileparts(mfilename('fullpath')));
assert(strcmp(which('rl_td3_scenario_runner'),fullfile(root,'src','rl_td3_scenario_runner.m')));
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:RF1:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('scene_set',sceneSet,'scene',n,'variant',variant,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('scene_set',sceneSet,'scene',n,'variant',variant,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; d=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    if string(policyFile)=="ADOPTED"
        [c0,~,source]=fusion_shared_rl_scenario_runner('configuration'); policy=c0.policy; z=struct('policy',policy);
        summary.actor_sha256=string(source.sha256(1));
    else
        z=load(char(policyFile),'policy'); policy=z.policy;
    end
    if sceneSet=="c1"
        C=c1_scenes(root); d=C.scenes{n}; init=C.initial_errors;
    elseif sceneSet=="v"
        V5=r5_scenes(root); d=V5.v{n}.scene; init=V5.v{n}.init;
    elseif sceneSet=="v2"
        V6=r6_scenes(root); d=V6.v2{n}.scene; init=V6.v2{n}.init;
    else
        S=unified_scenes(root); d=S.scenes{n};
        V=[.4 0; -.4 0; .2 deg2rad(5); -.2 -deg2rad(5)];
        init=struct('s',2,'ey',V(variant,1),'ePsi',V(variant,2));
    end
    a=d.row; summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps; summary.initial=init;
    rctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',560,'controller_interface',"ORIGINAL", ...
        'study_purpose',"RL_CANDIDATE_FREEZE_RF1_20261115",'training_exploration',false);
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
    assert(numel(tr.remaining)==size(tr.obs,2),'PFCS:RF1:Remaining','Remaining-path alignment failed.');
    tr.complete=any(tr.done) && tr.done(end) && sum(tr.done)==1;
    save(fullfile(caseDir,'transitions.mat'),'tr','-v7.3');
    summary.transitions=size(tr.obs,2); summary.complete=tr.complete;
catch ME
    summary.transition_exception=string(ME.message);
end
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:RF1:TruthIsolation','Truth isolation failed.');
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
assert(~isfile(file),'PFCS:RF1:Overwrite','Refusing to overwrite %s.',file);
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

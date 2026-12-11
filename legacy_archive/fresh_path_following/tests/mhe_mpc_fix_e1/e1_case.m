function summary=e1_case(root,c1,caseDir,name,retry,capture,mustMatch)
%E1_CASE One reserved, non-retriable rerun of a C1 MHE case (docs/MHE_MPC_FIX_E1_PROTOCOL.md).
% Uses the C1 declaration of `name`, adding shadow.mpc_rate_soft_retry (retry) and capture_qp_snapshots
% (capture) when requested. Compares the five logs with the C1 record (max abs difference, controller timing
% columns excluded; must be <= 1e-9 when mustMatch), counts retry ticks (controller exitflag <= 0 with
% fallbackCode 0) and runs the C1 analysis (unified_analyze, semantic D).
root=char(root); c1=char(c1); caseDir=char(caseDir); name=char(name);
retry=logical(retry); capture=logical(capture); mustMatch=logical(mustMatch);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
rec=fullfile(c1,'matrix',name);
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:E1:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('case',name,'retry',retry,'capture',capture,'started_utc',utcNow(), ...
    'retry_allowed',false));
summary=struct('case',name,'retry',retry,'capture',capture,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; d=[]; exception=[]; elapsed=NaN; snapshots={}; stats=struct(); cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    z=load(fullfile(rec,'predeclared.mat'),'declaration'); dec=z.declaration;
    n=str2double(regexp(name,'(?<=_s)\d+$','match','once'));
    C=c1_scenes(root); d=C.scenes{n}; a=d.row;
    assert(isequaln(a,dec.scene_row),'PFCS:E1:Scene','Scene %d differs from the C1 declaration.',n);
    shadow=dec.shadow;
    assert(~isfield(shadow,'capture_qp_snapshots') && ~isfield(shadow,'mpc_rate_soft_retry'), ...
        'PFCS:E1:Declaration','C1 declared no E1 or D2 switch.');
    if retry, shadow.mpc_rate_soft_retry=true; end
    if capture, shadow.capture_qp_snapshots=true; end
    watch=tic; fixed_mpc_scenario_runner('reset');
    if capture, anmpc_qp_snapshot_log("reset",struct('case',string(name))); end
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        dec.initial_errors,struct('rhoCalpha',1.1),a.requested_duration_s,dec.run_context,shadow,[]);
    elapsed=toc(watch);
    if capture, [snapshots,stats]=anmpc_qp_snapshot_log("get"); end
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','d','exception','elapsed','-v7.3');
if capture, save(fullfile(caseDir,'snapshots.mat'),'snapshots','stats','-v7.3'); end
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
c=r.logs.controller.values;
summary.retry_ticks=sum(c(:,7)<=0 & c(:,30)==0);
summary.retry_times_s=r.logs.controller.t(c(:,7)<=0 & c(:,30)==0).';
summary.fallback_ticks=sum(c(:,30)~=0);
summary.snapshot_count=numel(snapshots);
z=load(fullfile(rec,'run.mat'),'r'); o=z.r;
keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
pairs={'truth',o.logs.truth.values,r.logs.truth.values; ...
    'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
    'applied',o.logs.applied.values,r.logs.applied.values; ...
    'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
    'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
cmp=struct(); same=true;
for k=1:size(pairs,1), dmax=maxDiff(pairs{k,2},pairs{k,3}); cmp.([pairs{k,1} '_max_abs_difference'])=dmax; same=same && dmax<=1e-9; end
cmp.identical_to_c1=same; summary.comparison=cmp;
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:E1:TruthIsolation','Truth isolation failed.');
    s=unified_analyze(r,d,"D",elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
on=c(:,11)>.5; st=c(on,8);
summary.mpc_solve=struct('p95_s',prctile(st,95),'max_s',max(st),'ticks',numel(st));
if isfield(r.meta,'weight_schedule_options'), summary.weight_schedule=r.meta.weight_schedule_options; end
summary.case=name; summary.retry=retry; summary.capture=capture;
if mustMatch
    summary.passed=same && summary.retry_ticks==0 && summary.analysis_status=="COMPLETED";
else
    summary.passed=summary.analysis_status=="COMPLETED";
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(rmfield(summary,intersect(fieldnames(summary),{'extra','mhe','scoring'}))));
end

function d=maxDiff(a,b)
if ~isequal(size(a),size(b)), d=Inf; return; end
e=abs(a-b); e(a==b | (isnan(a)&isnan(b)))=0;
if any(isnan(e(:))), d=Inf; elseif isempty(e), d=0; else, d=max(e(:)); end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:E1:Overwrite','Refusing to overwrite %s.',file);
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

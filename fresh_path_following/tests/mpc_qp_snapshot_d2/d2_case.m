function summary=d2_case(root,c1,caseDir,capture)
%D2_CASE One reserved, non-retriable rerun of the C1 case mp5h_k3_s16 (docs/MPC_QP_SNAPSHOT_D2_PROTOCOL.md).
% Uses the C1 declaration unchanged (capture false) or with shadow.capture_qp_snapshots=true (capture true). The
% logs must equal the C1 record (max abs difference <= 1e-9, controller timing columns excluded). With capture the
% committed ANMPC QP snapshots are saved to snapshots.mat.
root=char(root); c1=char(c1); caseDir=char(caseDir); capture=logical(capture);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
name='mp5h_k3_s16'; rec=fullfile(c1,'matrix',name);
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:D2:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('case',name,'capture',capture,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('case',name,'capture',capture,'execution_status',"NOT_STARTED",'passed',false, ...
    'conclusion_allowed',false);
r=[]; exception=[]; elapsed=NaN; snapshots={}; stats=struct(); cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    z=load(fullfile(rec,'predeclared.mat'),'declaration'); dec=z.declaration;
    C=c1_scenes(root); d=C.scenes{16}; a=d.row;
    assert(isequaln(a,dec.scene_row),'PFCS:D2:Scene','Scene 16 differs from the C1 declaration.');
    shadow=dec.shadow;
    assert(~isfield(shadow,'capture_qp_snapshots'),'PFCS:D2:Declaration','C1 declared no snapshot switch.');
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
save(fullfile(caseDir,'run.mat'),'r','exception','elapsed','-v7.3');
if capture, save(fullfile(caseDir,'snapshots.mat'),'snapshots','stats','-v7.3'); end
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
z=load(fullfile(rec,'run.mat'),'r'); o=z.r;
keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
pairs={'truth',o.logs.truth.values,r.logs.truth.values; ...
    'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
    'applied',o.logs.applied.values,r.logs.applied.values; ...
    'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
    'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
cmp=struct(); ok=true;
for k=1:size(pairs,1), dmax=maxDiff(pairs{k,2},pairs{k,3}); cmp.([pairs{k,1} '_max_abs_difference'])=dmax; ok=ok && dmax<=1e-9; end
cmp.passed=ok; summary.comparison=cmp;
summary.fallback_ticks=sum(r.logs.controller.values(:,30)>0);
summary.snapshot_count=numel(snapshots); summary.snapshot_stats=stats;
summary.passed=ok;
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function d=maxDiff(a,b)
if ~isequal(size(a),size(b)), d=Inf; return; end
e=abs(a-b); e(a==b | (isnan(a)&isnan(b)))=0;
if any(isnan(e(:))), d=Inf; elseif isempty(e), d=0; else, d=max(e(:)); end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:D2:Overwrite','Refusing to overwrite %s.',file);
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

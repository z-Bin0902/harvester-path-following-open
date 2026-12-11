function summary=e2_case(root,c1,base,caseDir,holdFields,tStart,tEnd)
%E2_CASE One reserved, non-retriable rerun of mp5h_k3_s16 for docs/MHE_MPC_DIAG_E2_PROTOCOL.md.
% C1 declaration plus mpc_rate_soft_retry=true (the E1 target setting); holdFields "" adds nothing (reg),
% "wn"/"all" adds mpc_actuator_hold over [tStart, tEnd). Compares the five logs with the E1 target run in
% `base` (timing columns excluded), the controller rows before tStart separately, and runs the C1 analysis.
root=char(root); c1=char(c1); base=char(base); caseDir=char(caseDir); holdFields=string(holdFields);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
name='mp5h_k3_s16'; rec=fullfile(c1,'matrix',name);
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:E2:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('case',name,'hold_fields',holdFields,'t_start',tStart,'t_end',tEnd, ...
    'started_utc',utcNow(),'retry_allowed',false));
summary=struct('case',name,'hold_fields',holdFields,'t_start',tStart,'t_end',tEnd,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; d=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    z=load(fullfile(rec,'predeclared.mat'),'declaration'); dec=z.declaration;
    C=c1_scenes(root); d=C.scenes{16}; a=d.row;
    assert(isequaln(a,dec.scene_row),'PFCS:E2:Scene','Scene 16 differs from the C1 declaration.');
    shadow=dec.shadow;
    assert(~any(isfield(shadow,{'capture_qp_snapshots','mpc_rate_soft_retry','mpc_actuator_hold'})), ...
        'PFCS:E2:Declaration','C1 declared no D2, E1 or E2 switch.');
    shadow.mpc_rate_soft_retry=true;
    if strlength(holdFields)>0
        shadow.mpc_actuator_hold=struct('t_start',tStart,'t_end',tEnd,'fields',holdFields);
    end
    watch=tic; fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        dec.initial_errors,struct('rhoCalpha',1.1),a.requested_duration_s,dec.run_context,shadow,[]);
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
c=r.logs.controller.values;
summary.retry_ticks=sum(c(:,7)<=0 & c(:,30)==0);
summary.fallback_ticks=sum(c(:,30)~=0);
z=load(fullfile(base,'run.mat'),'r'); o=z.r;
keep=setdiff(1:30,[8 14 15 16 19 20 21 24]);
pairs={'truth',o.logs.truth.values,r.logs.truth.values; ...
    'controller',o.logs.controller.values(:,keep),r.logs.controller.values(:,keep); ...
    'applied',o.logs.applied.values,r.logs.applied.values; ...
    'mhe_estimate',o.logs.mhe.estimate.values,r.logs.mhe.estimate.values; ...
    'actuator',o.logs.mhe.actuator.values,r.logs.mhe.actuator.values};
cmp=struct(); same=true;
for k=1:size(pairs,1), dmax=maxDiff(pairs{k,2},pairs{k,3}); cmp.([pairs{k,1} '_max_abs_difference'])=dmax; same=same && dmax<=1e-9; end
cmp.identical_to_base=same;
% Controller rows before tStart (hold onset check) and the first differing controller tick.
to=o.logs.controller.t; tr=r.logs.controller.t; nC=min(numel(to),numel(tr));
assert(max(abs(to(1:nC)-tr(1:nC)))<1e-9,'PFCS:E2:ControllerGrid','Controller time grids differ.');
D=abs(o.logs.controller.values(1:nC,keep)-r.logs.controller.values(1:nC,keep)); D(isnan(D))=0;
rowDiff=max(D,[],2); pre=tr(1:nC)<tStart-1e-9;
cmp.controller_pre_start_max_abs_difference=max([0; rowDiff(pre)]);
first=find(rowDiff>1e-9,1); cmp.first_controller_difference_t_s=[];
if ~isempty(first), cmp.first_controller_difference_t_s=tr(first); end
summary.comparison=cmp;
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:E2:TruthIsolation','Truth isolation failed.');
    s=unified_analyze(r,d,"D",elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
summary.case=name; summary.hold_fields=holdFields;
if strlength(holdFields)==0
    summary.passed=same && summary.analysis_status=="COMPLETED";
else
    summary.passed=summary.analysis_status=="COMPLETED" && cmp.controller_pre_start_max_abs_difference<=1e-9;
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
assert(~isfile(file),'PFCS:E2:Overwrite','Refusing to overwrite %s.',file);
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

function summary=rlu_case(root,res,caseDir,n)
%RLU_CASE One reserved, non-retriable frozen-RL trajectory of docs/RL_UNIFIED_COMPARE_PROTOCOL.md.
% Same call as the RL arm of tests/unified_four_algorithm_20261023/unified_case.m (baseline
% condition, unified scene n). The scene declaration is rebuilt and compared with the 10-23 record
% before simulating; the new trajectory is then compared point by point with the 10-23 record
% (reproduction gate). Truth enters Analysis only.
root=char(root); res=char(res); caseDir=char(caseDir);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('rl_td3_scenario_runner'),fullfile(root,'src','rl_td3_scenario_runner.m')));
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:RLU:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',"RL",'scene',n,'started_utc',utcNow(),'retry_allowed',false));
unified=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(unified,'manifest.json')));
oldId=manifest([manifest.condition_index]==1 & [manifest.scene]==n & strcmp({manifest.arm},'RL')).case_id;
oldDir=fullfile(unified,sprintf('case_%03d',oldId));
summary=struct('arm',"RL",'scene',n,'old_case_id',oldId,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; exception=[]; elapsed=NaN; policy=[];
cleanup=onCleanup(@resetHarness);
try
    S=unified_scenes(root); d=S.scenes{n}; a=d.row; k=1; entry=manifest(oldId);
    assert(entry.case_id==oldId,'PFCS:RLU:Manifest','Manifest order differs.');
    summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    variant=[]; loadId="empty"; override=struct('rhoCalpha',1.1);
    initial=struct('s',2,'ey',.4,'ePsi',0); wallLimit=820;
    declaration=struct('entry',entry,'condition',S.condition_names(k),'scene_row',a, ...
        'path',d.path,'variant',variant,'load_id',loadId,'plant_override',override, ...
        'initial',initial,'wall_limit_s',wallLimit,'weights',S.weights,'conclusion_allowed',false);
    old=load(fullfile(oldDir,'predeclared.mat'),'declaration');
    summary.declaration_equal=isequaln(old.declaration,declaration);
    assert(summary.declaration_equal,'PFCS:RLU:Declaration','Scene declaration differs from the 10-23 RL record.');
    [c0,~,source]=fusion_shared_rl_scenario_runner('configuration'); policy=c0.policy;
    summary.actor_sha256=source.sha256(1);
    rctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',wallLimit, ...
        'controller_interface',"ORIGINAL",'model_file',string(fullfile(caseDir,'model_rl.slx')), ...
        'study_purpose',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'training_exploration',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','rctx','-v7.3');
    watch=tic;
    r=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
        initial,a.requested_duration_s,policy,override,rctx,variant);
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
summary.wall_timeout=string(r.termination.logical_reason)=="WALL_CLOCK_TIMEOUT" || ...
    (isfield(r.meta,'wall_clock_timeout_observed') && logical(r.meta.wall_clock_timeout_observed));
summary.execution_status="COMPLETED"; if summary.wall_timeout, summary.execution_status="WALL_TIMEOUT"; end
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:RLU:TruthIsolation','Truth isolation failed.');
    summary.actor_replay=restored_shared_rl_baseline_analysis('replay',r,policy,restored_shared_rl_baseline_protocol());
    s=unified_analyze(r,d,"RL",elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.arm="RL"; summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
try
    q=load(fullfile(oldDir,'run.mat'),'r'); summary.reproduction=compareLogs(q.r,r);
catch ME
    summary.reproduction=struct('passed',false,'error',string(ME.message));
end
summary.passed=summary.analysis_status=="COMPLETED";
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function cmp=compareLogs(old,new)
% Every top-level log with t/values: same length and max |difference| <= 1e-9 (NaN at the same places).
fo=sort(fieldnames(old.logs)); fn=sort(fieldnames(new.logs));
cmp=struct('same_fields',isequal(fo,fn),'compared',{{}},'same_lengths',true,'same_nan',true, ...
    'max_abs_difference',0,'worst_log',"",'termination_time_difference_s',NaN);
for j=1:numel(fo)
    name=fo{j}; if ~isfield(new.logs,name), continue; end
    a=old.logs.(name); b=new.logs.(name);
    if ~(isstruct(a) && isfield(a,'values') && isstruct(b) && isfield(b,'values')), continue; end
    cmp.compared{end+1}=name;
    if ~isequal(size(a.values),size(b.values)) || ~isequal(size(a.t),size(b.t))
        cmp.same_lengths=false; continue;
    end
    x=double([a.t(:);a.values(:)]); y=double([b.t(:);b.values(:)]);
    if ~isequal(isnan(x),isnan(y)), cmp.same_nan=false; end
    m=max(abs(x-y),[],'omitnan'); if isempty(m), m=0; end
    if m>cmp.max_abs_difference, cmp.max_abs_difference=m; cmp.worst_log=string(name); end
end
if isfield(old,'termination') && isfield(new,'termination') && isfield(old.termination,'logical_time_s') ...
        && isfield(new.termination,'logical_time_s')
    cmp.termination_time_difference_s=abs(old.termination.logical_time_s-new.termination.logical_time_s);
end
cmp.passed=cmp.same_fields && cmp.same_lengths && cmp.same_nan && ~isempty(cmp.compared) && ...
    cmp.max_abs_difference<=1e-9 && ~(cmp.termination_time_difference_s>1e-9);
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:RLU:Overwrite','Refusing to overwrite %s.',file);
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

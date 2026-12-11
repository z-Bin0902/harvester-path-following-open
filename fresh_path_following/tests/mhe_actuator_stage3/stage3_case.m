function summary=stage3_case(root,res,caseDir,arm,mismatch,n)
%STAGE3_CASE One reserved, non-retriable trajectory of the stage-3 protocol.
% Matrix platform, empty load, unified scene n. Arms F (Fixed-MPC), M (MHE-MPC,
% theta adaptive), MP (M + online actuator identification, rate_rms gate), all
% with the second-order actuator and the steady-state reference; controller
% initial settings by mismatch level K0..K4 (Plant untouched). Regression arms
% A, D (unified cases) and A2, D2 (stage-2 records) use their original options.
root=char(root); res=char(res); caseDir=char(caseDir); arm=string(arm); mismatch=string(mismatch);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:Stage3:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',arm,'mismatch',mismatch,'scene',n,'started_utc',utcNow(),'retry_allowed',false));
unified=fullfile(root,'results','unified_four_algorithm_20261023');
stage2=fullfile(root,'results','mhe_actuator_stage2_20261024');
manifest=jsondecode(fileread(fullfile(unified,'manifest.json')));
caseOf=@(a)manifest([manifest.condition_index]==1 & [manifest.scene]==n & strcmp({manifest.arm},a)).case_id;
summary=struct('arm',arm,'mismatch',mismatch,'scene',n,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'passed',false,'conclusion_allowed',false);
r=[]; exception=[]; elapsed=NaN;
cleanup=onCleanup(@resetHarness);
try
    P=jsondecode(fileread(fullfile(stage2,'peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
    levels=struct('K0',[1 pe.wn pe.zeta 0],'K1',[.6 pe.wn pe.zeta 0],'K2',[1 1.5 .9 0], ...
        'K3',[1 pe.wn pe.zeta 1.5],'K4',[.6 1.5 .9 1.5]);
    S=unified_scenes(root); d=S.scenes{n}; a=d.row;
    summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
        'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
    shadowD=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    peff=struct('wn',pe.wn,'zeta',pe.zeta,'offset_deg',0);
    switch arm
        case "A", shadow=[];
        case "D", shadow=shadowD;
        case "A2", shadow=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second",'mpc_actuator_parameters',peff);
        case "D2"
            shadow=shadowD; shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
            shadow.mpc_actuator_parameters=peff;
        case {"F","M","MP"}
            v=levels.(char(mismatch));
            q=struct('wn',v(2),'zeta',v(3),'offset_deg',v(4));
            if arm=="F"
                shadow=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second");
            else
                shadow=shadowD; shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
                if arm=="MP"
                    shadow.actuator_identification=true; shadow.mpc_actuator_source="mhe";
                    shadow.actuator_identification_gate="rate_rms";
                end
            end
            shadow.mpc_actuator_parameters=q; shadow.mpc_reference_model="steady_state";
            if v(1)~=1, shadow.controller_calpha_scale=v(1); end
        otherwise
            error('PFCS:Stage3:Arm','Unknown arm %s.',arm);
    end
    declaration=struct('arm',arm,'mismatch',mismatch,'scene_row',a,'shadow',shadow,'conclusion_allowed',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
    watch=tic;
    fixed_mpc_scenario_runner('reset');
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
    if ~isempty(r), summary.termination=r.termination; end
    writeJson(fullfile(caseDir,'summary.json'),summary); fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:Stage3:TruthIsolation','Truth isolation failed.');
    semantic=struct('A',"A",'A2',"A",'F',"A",'D',"D",'D2',"D",'M',"D",'MP',"D");
    s=unified_analyze(r,d,semantic.(char(arm)),elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.arm=arm; summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
if isfield(r.meta,'stage3_options'), summary.stage3_options=r.meta.stage3_options; end
if isfield(r.logs,'mhe') && isfield(r.logs.mhe,'actuator')
    e=r.logs.mhe.actuator.named; t=r.logs.mhe.actuator.t;
    writematrix([t(:),e.valid,e.wn,e.zeta,rad2deg(e.offset),e.updates],fullfile(caseDir,'actuator_estimate.csv'));
    summary.identification=struct('updates',e.updates(end),'final_wn',e.wn(end),'final_zeta',e.zeta(end), ...
        'final_offset_deg',rad2deg(e.offset(end)),'first_valid_t',firstOr(t(e.valid>.5)));
end
if ismember(arm,["A","D","A2","D2"])
    if ismember(arm,["A","D"])
        q=load(fullfile(unified,sprintf('case_%03d',caseOf(char(arm))),'run.mat'),'r');
    else
        q=load(fullfile(stage2,'matrix',sprintf('%s_c1_s%02d',lower(arm),n),'run.mat'),'r');
    end
    old=q.r; c=r.logs.controller.values; u=r.logs.applied.values;
    cmp=struct('same_lengths',isequal(size(old.logs.controller.values),size(c)) && isequal(size(old.logs.applied.values),size(u)), ...
        'ey_max_abs_difference',NaN,'command_max_abs_difference',NaN);
    if cmp.same_lengths
        cmp.ey_max_abs_difference=max(abs(old.logs.controller.values(:,1)-c(:,1)));
        cmp.command_max_abs_difference=max(abs(old.logs.applied.values(:)-u(:)));
    end
    cmp.passed=cmp.same_lengths && cmp.ey_max_abs_difference<=1e-9 && cmp.command_max_abs_difference<=1e-9;
    summary.regression=cmp; summary.passed=cmp.passed;
else
    summary.passed=summary.analysis_status=="COMPLETED";
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function v=firstOr(x)
if isempty(x), v=NaN; else, v=x(1); end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:Stage3:Overwrite','Refusing to overwrite %s.',file);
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

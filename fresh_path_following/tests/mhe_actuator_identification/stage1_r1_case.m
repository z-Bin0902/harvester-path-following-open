function summary=stage1_r1_case(root,out,arm)
%STAGE1_R1_CASE One reserved, non-retriable R1 trajectory of the stage-1 protocol.
% Matrix platform, empty load, turn_left 2.0 m/s (unified scene 6), with the
% unified-test call conventions. Arms: A and D repeat unified cases 23/24 with
% their original options and are compared point by point with those sealed
% records; A_PRIME (second-order nominal actuator, MHE ignored) and D_PRIME
% (D options + actuator identification + second-order MHE actuator) are smoke
% runs. The harness integrity assertions (U5) run inside every build.
root=char(root); out=char(out); arm=string(arm);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')), ...
    'Production runner must resolve from src.');
caseDir=fullfile(out,char("r1_"+lower(arm))); if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:Stage1:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',arm,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('arm',arm,'execution_status',"NOT_STARTED",'conclusion_allowed',false);
r=[]; exception=[]; elapsed=NaN;
cleanup=onCleanup(@resetHarness);
try
    S=unified_scenes(root); d=S.scenes{6}; a=d.row;
    assert(contains(string(a.path_id),"turn_left") && a.speed_mps==2,'Scene 6 is not turn_left at 2.0 m/s.');
    override=struct('rhoCalpha',1.1); initial=struct('s',2,'ey',.4,'ePsi',0);
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
    shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    switch arm
        case "A", shadow=[]; reference=23;
        case "D", reference=24;
        case "A_PRIME"
            shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
            shadow.mpc_use_mhe_estimate=false; reference=[];
        case "D_PRIME"
            shadow.actuator_identification=true; shadow.mpc_actuator_model="second";
            shadow.mpc_actuator_source="mhe"; reference=[];
        otherwise, error('PFCS:Stage1:Arm','Unknown arm %s.',arm);
    end
    declaration=struct('arm',arm,'scene_row',a,'load_id',"empty",'plant_override',override, ...
        'initial',initial,'run_context',ctx,'shadow',shadow,'reference_case',reference,'conclusion_allowed',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
    watch=tic;
    fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        initial,override,a.requested_duration_s,ctx,shadow,[]);
    elapsed=toc(watch);
catch ME
    exception=exceptionRecord(ME);
end
save(fullfile(caseDir,'run.mat'),'r','exception','elapsed','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary);
    fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
summary.termination=string(r.termination.logical_reason);
summary.path_end_reached=logical(r.termination.path_end_reached);
summary.controller_fault_observed=logical(r.termination.controller_fault_observed);
summary.truth_isolation=logical(r.meta.truth_isolation_wiring_verified);
c=r.logs.controller.values; u=r.logs.applied.values;
summary.finite=all(isfinite(u(:))) && all(isfinite(c(:,1))) && all(isfinite(r.logs.truth.values(:)));
summary.ticks=size(c,1);
summary.ey_rmse_m=sqrt(mean(c(:,1).^2)); summary.ey_max_abs_m=max(abs(c(:,1)));
summary.max_abs_command_deg=rad2deg(max(abs(u)));
summary.qp_exitflag_not_one=nnz(c(:,7)~=1 & c(:,5)>.5 & c(:,11)>.5);   % active ticks only
if ismember(arm,["A","D"])
    q=load(fullfile(root,'results','unified_four_algorithm_20261023',sprintf('case_%03d',reference),'run.mat'),'r');
    old=q.r; cmp=struct('reference_case',reference);
    cmp.same_lengths=isequal(size(old.logs.controller.values),size(c)) && isequal(size(old.logs.applied.values),size(u));
    if cmp.same_lengths
        cmp.ey_max_abs_difference=max(abs(old.logs.controller.values(:,1)-c(:,1)));
        cmp.command_max_abs_difference=max(abs(old.logs.applied.values(:)-u(:)));
        cmp.sensor_max_abs_difference=max(abs(old.logs.sensor.values(:)-r.logs.sensor.values(:)));
    else
        cmp.ey_max_abs_difference=NaN; cmp.command_max_abs_difference=NaN; cmp.sensor_max_abs_difference=NaN;
    end
    cmp.truth_same_size=isequal(size(old.logs.truth.values),size(r.logs.truth.values));
    if cmp.truth_same_size
        cmp.truth_max_abs_difference=max(abs(old.logs.truth.values(:)-r.logs.truth.values(:)));
    end
    if arm=="D"
        cmp.mhe_estimate_max_abs_difference=max(abs(old.logs.mhe.estimate.values(:)-r.logs.mhe.estimate.values(:)));
    end
    cmp.passed=cmp.same_lengths && cmp.ey_max_abs_difference<=1e-9 && cmp.command_max_abs_difference<=1e-9;
    summary.regression=cmp; summary.passed=cmp.passed;
else
    summary.passed=summary.path_end_reached && summary.finite;
    summary.actuator_options=r.meta.anmpc_actuator_options;
    if arm=="D_PRIME"
        e=r.logs.mhe.actuator.named;
        last=find(e.valid>.5,1,'last');
        summary.identification=struct('updates',e.updates(end),'valid_at_end',e.valid(end)>.5);
        if ~isempty(last)
            summary.identification.last_valid=struct('t',r.logs.mhe.actuator.t(last),'wn',e.wn(last), ...
                'zeta',e.zeta(last),'offset_deg',rad2deg(e.offset(last)),'fit_rms_deg',e.fitRmsDeg(last));
        end
    end
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function value=exceptionRecord(e)
value=struct('identifier',string(e.identifier),'message',string(e.message), ...
    'report',string(getReport(e,'extended','hyperlinks','off')));
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:Stage1:Overwrite','Refusing to overwrite %s.',file);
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

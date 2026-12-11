function summary=stage1b_r2_case(root,out,arm,scene)
%STAGE1B_R2_CASE One reserved, non-retriable R2 trajectory (stage-1b protocol).
% Matrix platform, empty load, unified scene `scene`, unified-test call
% conventions. Arms: A, D, A_PRIME0 (stage-1 A-prime) are regressions against
% sealed records; A_PRIME, D_F, D_PRIME use the fixed effective parameters
% P_eff frozen by T1 (offline_attempt_*/offline_summary.json).
root=char(root); out=char(out); arm=string(arm);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
caseDir=fullfile(out,sprintf('r2_%s_s%02d',lower(arm),scene)); if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:Stage1b:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',arm,'scene',scene,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('arm',arm,'scene',scene,'execution_status',"NOT_STARTED",'conclusion_allowed',false);
band=struct('wn',[2.0 2.5],'zeta',[.45 .70],'offsetDeg',.3);
unifiedA=containers.Map({3,4,6,12},{11,15,23,48}); unifiedD=containers.Map({3,4,6,12},{12,16,24,49});
r=[]; exception=[]; elapsed=NaN;
cleanup=onCleanup(@resetHarness);
try
    offline=dir(fullfile(out,'offline_attempt_*','offline_summary.json'));
    s1=jsondecode(fileread(fullfile(offline(end).folder,offline(end).name)));
    assert(s1.validation_passed && isempty(s1.stop),'T1 did not validate a gate.');
    peff=struct('wn',s1.P_eff.wn,'zeta',s1.P_eff.zeta,'offset_deg',s1.P_eff.offset_deg);
    S=unified_scenes(root); d=S.scenes{scene}; a=d.row;
    override=struct('rhoCalpha',1.1); initial=struct('s',2,'ey',.4,'ePsi',0);
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
    shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    reference="";
    switch arm
        case "A", shadow=[]; reference=sprintf('unified case %d',unifiedA(scene));
        case "D", reference=sprintf('unified case %d',unifiedD(scene));
        case "A_PRIME0"
            shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
            shadow.mpc_use_mhe_estimate=false; reference="stage1 r1_a_prime";
        case "A_PRIME"
            shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
            shadow.mpc_use_mhe_estimate=false; shadow.mpc_actuator_parameters=peff;
        case "D_F"
            shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
            shadow.mpc_actuator_parameters=peff;
        case "D_PRIME"
            shadow.actuator_identification=true; shadow.mpc_actuator_model="second";
            shadow.mpc_actuator_source="mhe"; shadow.mpc_actuator_parameters=peff;
        otherwise, error('PFCS:Stage1b:Arm','Unknown arm %s.',arm);
    end
    declaration=struct('arm',arm,'scene',scene,'scene_row',a,'load_id',"empty",'plant_override',override, ...
        'initial',initial,'run_context',ctx,'shadow',shadow,'P_eff',peff,'reference',reference, ...
        'conclusion_allowed',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
    watch=tic;
    fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        initial,override,a.requested_duration_s,ctx,shadow,[]);
    elapsed=toc(watch);
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','exception','elapsed','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.passed=false;
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary);
    fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.execution_status="COMPLETED";
summary.termination=string(r.termination.logical_reason);
summary.path_end_reached=logical(r.termination.path_end_reached);
summary.controller_fault_observed=logical(r.termination.controller_fault_observed);
c=r.logs.controller.values; u=r.logs.applied.values;
summary.finite=all(isfinite(u(:))) && all(isfinite(c(:,1))) && all(isfinite(r.logs.truth.values(:)));
summary.ticks=size(c,1); summary.ey_rmse_m=sqrt(mean(c(:,1).^2));
summary.qp_exitflag_not_one=nnz(c(:,7)~=1 & c(:,5)>.5 & c(:,11)>.5);
if isfield(r.meta,'anmpc_actuator_options'), summary.actuator_options=r.meta.anmpc_actuator_options; end
if ismember(arm,["A","D","A_PRIME0"])
    if arm=="A_PRIME0"
        q=load(fullfile(root,'results','mhe_actuator_identification_stage1_20261023','r1_a_prime','run.mat'),'r');
    elseif arm=="A"
        q=load(fullfile(root,'results','unified_four_algorithm_20261023',sprintf('case_%03d',unifiedA(scene)),'run.mat'),'r');
    else
        q=load(fullfile(root,'results','unified_four_algorithm_20261023',sprintf('case_%03d',unifiedD(scene)),'run.mat'),'r');
    end
    old=q.r; cmp=struct('reference',reference);
    cmp.same_lengths=isequal(size(old.logs.controller.values),size(c)) && isequal(size(old.logs.applied.values),size(u));
    cmp.ey_max_abs_difference=NaN; cmp.command_max_abs_difference=NaN; cmp.truth_max_abs_difference=NaN;
    if cmp.same_lengths
        cmp.ey_max_abs_difference=max(abs(old.logs.controller.values(:,1)-c(:,1)));
        cmp.command_max_abs_difference=max(abs(old.logs.applied.values(:)-u(:)));
    end
    if isequal(size(old.logs.truth.values),size(r.logs.truth.values))
        cmp.truth_max_abs_difference=max(abs(old.logs.truth.values(:)-r.logs.truth.values(:)));
    end
    cmp.passed=cmp.same_lengths && cmp.ey_max_abs_difference<=1e-9 && cmp.command_max_abs_difference<=1e-9;
    summary.regression=cmp; summary.passed=cmp.passed;
else
    summary.passed=summary.path_end_reached && summary.finite && ~summary.controller_fault_observed;
    if arm=="D_PRIME"
        e=r.logs.mhe.actuator.named; upd=[e.updates(1)>0;diff(e.updates)>0];
        wn=e.wn(upd); ze=e.zeta(upd); off=rad2deg(e.offset(upd));
        inside=wn>=band.wn(1) & wn<=band.wn(2) & ze>=band.zeta(1) & ze<=band.zeta(2) & abs(off)<=band.offsetDeg;
        summary.identification=struct('accepted',nnz(upd),'out_of_band',nnz(~inside), ...
            'first_valid_t',firstOr(r.logs.mhe.actuator.t(e.valid>.5)),'wn_range',rangeOr(wn), ...
            'zeta_range',rangeOr(ze),'offset_deg_range',rangeOr(off));
        summary.passed=summary.passed && nnz(~inside)==0;
    end
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function v=firstOr(x)
if isempty(x), v=NaN; else, v=x(1); end
end

function v=rangeOr(x)
if isempty(x), v=[NaN NaN]; else, v=[min(x) max(x)]; end
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:Stage1b:Overwrite','Refusing to overwrite %s.',file);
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

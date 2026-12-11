function summary=r6_mpg(root,caseDir,set,k)
%R6_MPG One reserved, non-retriable frozen-MPG (K0) reference run on validation scene k of set "v2" (1..9) of
% docs/RL_BC_SELECT_R6_PROTOCOL.md (scoring baseline only, never training data); scene and initial errors from
% r6_scenes; copy of r5_teacher (docs/RL_BC_TURNIN_R5_PROTOCOL.md) and r2_teacher (docs/RL_BC_IMPROVE_R2_PROTOCOL.md). Declaration as the C1 MPG arm at <= 1.25 m/s and the MP5H arm at 2.0 m/s
% (docs/MHE_MPC_FREEZE.md), K0 actuator parameters, rhoCalpha 1.1, ode15s. Analysis (Truth only here) adds the
% outcome and the steering-equation excursion count used by the teacher quality gate.
root=char(root); caseDir=char(caseDir); set=char(set);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','unified_four_algorithm_20261023'), ...
    fullfile(root,'tests','mpc_confirm_c1'),fullfile(root,'tests','rl_bc_improve_r2'),fullfile(root,'tests','rl_bc_turnin_r5'),fileparts(mfilename('fullpath')));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')));
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:R6:RepeatedAttempt','This run already started; retries are forbidden.');
writeJson(startedFile,struct('teacher_set',string(set),'teacher_scene',k,'started_utc',utcNow(),'retry_allowed',false));
summary=struct('teacher_set',string(set),'teacher_scene',k,'execution_status',"NOT_STARTED",'analysis_status',"NOT_STARTED", ...
    'passed',false,'conclusion_allowed',false);
r=[]; d=[]; exception=[]; elapsed=NaN; cleanup=onCleanup(@resetHarness); %#ok<NASGU>
try
    P=jsondecode(fileread(fullfile(root,'results','mhe_actuator_stage2_20261024','peff_attempt_01','peff_summary.json'))); pe=P.P_eff;
    R=r6_scenes(root); e=R.(set){k}; d=e.scene; a=d.row; init=e.init; summary.label=string(e.label);
    summary.initial=init;
    summary.scenario_order=a.scenario_order; summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
        'phase',"NOMINAL_CANDIDATE",'weights',R.unified.weights);
    shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    shadow.mpc_actuator_model="second"; shadow.actuator_identification=true; shadow.mpc_actuator_source="mhe";
    shadow.actuator_identification_gate="burst_hybrid";
    shadow.mpc_actuator_parameters=struct('wn',pe.wn,'zeta',pe.zeta,'offset_deg',0);
    shadow.mpc_reference_model="steady_state_blend";
    if a.speed_mps<=1.25+1e-12, shadow.mpc_weight_schedule=struct('mode',"constant",'gain',2); end
    declaration=struct('arm',"MPG_V2_REFERENCE_R6",'teacher_set',string(set),'mismatch',"K0",'scene_row',a,'path_id',string(a.path_id), ...
        'initial_errors',init,'shadow',shadow,'run_context',ctx,'conclusion_allowed',false);
    save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
    watch=tic; fixed_mpc_scenario_runner('reset');
    r=fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
        init,struct('rhoCalpha',1.1),a.requested_duration_s,ctx,shadow,[]);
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
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:R6:TruthIsolation','Truth isolation failed.');
    s=unified_analyze(r,d,"D",elapsed,1,caseDir,[]);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    P0=init_pfcs18_params(); st=steeringResidual(r,P0.plant);
    summary.steering_excursions=st.excursions; summary.steering_resid_max_degps2=st.resid_max;
    summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
c=r.logs.controller.values; on=c(:,11)>.5; stv=c(on,8);
summary.mpc_solve=struct('p95_s',prctile(stv,95),'max_s',max(stv),'ticks',numel(stv));
summary.passed=summary.analysis_status=="COMPLETED";
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(rmfield(summary,intersect(fieldnames(summary),{'extra','mhe','scoring'}))));
end

function s=steeringResidual(r,p)
% Same check as r1_data / I1 (Analysis only).
[t,iu]=unique(r.logs.truth.t,'last'); v=r.logs.truth.values(iu,:);
d=v(:,7); dd=v(:,8); zh=v(:,34); dt=diff(t); a=@(x)(x(1:end-1)+x(2:end))/2;
acc=p.steerWn^2*(a(zh)-a(d))-2*p.steerZeta*p.steerWn*a(dd); ad=a(dd); tol=p.projectionTolerance;
acc(ad>=p.deltaRateMax-tol & acc>0)=0; acc(ad<=-p.deltaRateMax+tol & acc<0)=0;
res=rad2deg(diff(dd)./max(dt,eps)-acc); res(dt<=0)=0;
big=abs(res)>50; st=find(big & ~[false; big(1:end-1)]); en=find(big & ~[big(2:end); false]);
dur=t(en+1)-t(st);
s=struct('excursions',sum(dur>=0.005),'resid_max',max([0; abs(res)]));
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:R6:Overwrite','Refusing to overwrite %s.',file);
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

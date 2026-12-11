function summary=stage2_case(root,res,caseDir,arm,k,n)
%STAGE2_CASE One reserved, non-retriable trajectory of the stage-2 protocol.
% Unified-test conventions (tests/unified_four_algorithm_20261023/unified_case.m):
% same scenes, conditions, Plant binding, initial state, seed, weights and
% fusion configuration. Arms: A, D, FUSION, A_PRIME0 (regression gate) and
% A2, D2, FUSION2 (opt-in second-order MPC actuator with the P1 parameters).
% RL is not rerun; fusion arms bridge onto the sealed unified RL record.
root=char(root); res=char(res); caseDir=char(caseDir); arm=string(arm);
addpath(root,fullfile(root,'src'),fullfile(root,'tests','frozen_fusion_evidence'), ...
    fullfile(root,'tests','unified_four_algorithm_20261023'));
assert(strcmp(which('fixed_mpc_scenario_runner'),fullfile(root,'src','fixed_mpc_scenario_runner.m')) && ...
    strcmp(which('fusion_mpc_core_step'),fullfile(root,'src','fusion_mpc_core_step.m')),'Production code must resolve from src.');
if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:Stage2:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('arm',arm,'condition',k,'scene',n,'started_utc',utcNow(),'retry_allowed',false));
unified=fullfile(root,'results','unified_four_algorithm_20261023');
manifest=jsondecode(fileread(fullfile(unified,'manifest.json')));
caseOf=@(a)manifest([manifest.condition_index]==k & [manifest.scene]==n & strcmp({manifest.arm},a)).case_id;
rlCase=caseOf('RL');
summary=struct('arm',arm,'condition_index',k,'scene',n,'execution_status',"NOT_STARTED", ...
    'analysis_status',"NOT_STARTED",'wall_timeout',false,'passed',false,'conclusion_allowed',false);
r=[]; raw=[]; exception=[]; elapsed=NaN; mheCfg=[]; policy=[];
cleanup=onCleanup(@resetHarness);
try
    p1=dir(fullfile(res,'peff_attempt_*','peff_summary.json'));
    P=jsondecode(fileread(fullfile(p1(end).folder,p1(end).name)));
    assert(P.passed,'P1 did not pass.'); peff=struct('wn',P.P_eff.wn,'zeta',P.P_eff.zeta,'offset_deg',P.P_eff.offset_deg);
    S=unified_scenes(root); d=S.scenes{n}; a=d.row;
    summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps; summary.condition=S.condition_names(k);
    variant=[]; loadId="empty"; override=struct('rhoCalpha',1.1);
    if k>1, variant=S.variants{k,n}; loadId="variant"; override=struct(); end
    initial=struct('s',2,'ey',.4,'ePsi',0); wallLimit=820;
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
    shadowD=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    declaration=struct('arm',arm,'condition',S.condition_names(k),'scene_row',a,'variant',variant, ...
        'load_id',loadId,'plant_override',override,'initial',initial,'P_eff',peff,'conclusion_allowed',false);
    watch=tic;
    switch arm
        case {"A","A2","D","D2","A_PRIME0"}
            shadow=[];
            if arm=="A2"
                shadow=struct('enabled',false,'mode',"M0",'mpc_actuator_model',"second",'mpc_actuator_parameters',peff);
            elseif arm=="D"
                shadow=shadowD;
            elseif arm=="D2"
                shadow=shadowD; shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
                shadow.mpc_actuator_parameters=peff;
            elseif arm=="A_PRIME0"
                shadow=shadowD; shadow.mpc_actuator_model="second"; shadow.mpc_actuator_source="nominal";
                shadow.mpc_use_mhe_estimate=false;
            end
            declaration.shadow=shadow;
            save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
            fixed_mpc_scenario_runner('reset');
            r=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
                initial,override,a.requested_duration_s,ctx,shadow,variant);
        case {"FUSION","FUSION2"}
            [c,v,~]=fusion_shared_rl_scenario_runner('matrix_configuration',d,"FUSION",wallLimit);
            c.feedback_mode="FULL";
            c.mhe.inputReconstruction="linear_measured";
            c.mhe.curvatureReconstruction="path_station";
            if arm=="FUSION2"
                c.mpc.actuatorModel="second";
                c.nom.actuator=struct('wn',peff.wn,'zeta',peff.zeta,'offset',deg2rad(peff.offset_deg),'rate',c.mpc.rateMax);
            end
            if k>1
                [plant,np,forcing]=pfcs_mismatch_plant_bind(variant,a.requested_duration_s);
                nom=fusion_mpc_nominal_model(np);
                assert(max(abs(nom.modelGain-c.nom.modelGain))<1e-10,'PFCS:Stage2:Nominal','Fusion nominal differs.');
                props=pfcs_mass_properties(plant.massModel,0); q=reference_path_eval(c.path,2);
                lever=c.reference.controlPointX-props.lr;
                x=v.plant.x0; x(1)=q.X-.4*sin(q.psi)-lever*cos(q.psi); x(2)=q.Y+.4*cos(q.psi)-lever*sin(q.psi);
                plant.x0=x; v.plant=plant;
                v.environment_data=[forcing.lateral_force_data(:,1), ...
                    repmat([v.vxRef,0,0,0,0,forcing.height_m,v.muX,v.muY],size(forcing.lateral_force_data,1),1)];
                v.environment_data(:,4)=forcing.lateral_force_data(:,2);
            end
            mheCfg=c.mhe; policy=c.policy;
            declaration.fusion_configuration=rmfield(c,'policy'); declaration.fusion_scenario=v;
            save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
            raw=frozen_evidence_scenario(c,v,fullfile(caseDir,'model_fusion.slx'));
            r=restored_shared_rl_baseline_analysis('bridge',raw,loadRun(unified,rlCase));
        otherwise
            error('PFCS:Stage2:Arm','Unknown arm %s.',arm);
    end
    elapsed=toc(watch);
catch ME
    exception=struct('identifier',string(ME.identifier),'message',string(ME.message), ...
        'report',string(getReport(ME,'extended','hyperlinks','off')));
end
save(fullfile(caseDir,'run.mat'),'r','raw','exception','elapsed','-v7.3');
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
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:Stage2:TruthIsolation','Truth isolation failed.');
    rl=loadRun(unified,rlCase);
    summary.initial_truth_difference=max(abs(r.logs.truth.values(1,:)-rl.logs.truth.values(1,:)));
    summary.initial_sensor_difference=max(abs(r.logs.sensor.values(1,:)-rl.logs.sensor.values(1,:)));
    assert(summary.initial_truth_difference<1e-9 && summary.initial_sensor_difference<1e-9, ...
        'PFCS:Stage2:InitialState','Initial Plant/Sensor state differs from the RL record.');
    if ismember(arm,["FUSION","FUSION2"])
        summary.actor_replay=restored_shared_rl_baseline_analysis('replay',r,policy,restored_shared_rl_baseline_protocol());
    end
    semantic=struct('A',"A",'A2',"A",'D',"D",'D2',"D",'A_PRIME0',"D",'FUSION',"FUSION",'FUSION2',"FUSION");
    s=unified_analyze(r,d,semantic.(char(arm)),elapsed,k,caseDir,mheCfg);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.arm=arm; summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=struct('identifier',string(ME.identifier), ...
        'message',string(ME.message),'report',string(getReport(ME,'extended','hyperlinks','off')));
end
if isfield(r.meta,'fixed_actuator_options'), summary.fixed_actuator_options=r.meta.fixed_actuator_options; end
if isfield(r.meta,'anmpc_actuator_options'), summary.anmpc_actuator_options=r.meta.anmpc_actuator_options; end
if ismember(arm,["A","D","FUSION","A_PRIME0"])
    if arm=="A_PRIME0"
        q=load(fullfile(root,'results','mhe_actuator_identification_stage1_20261023','r1_a_prime','run.mat'),'r'); old=q.r;
    else
        old=loadRun(unified,caseOf(char(arm)));
    end
    cmp=struct('same_lengths',isequal(size(old.logs.controller.values),size(r.logs.controller.values)) && ...
        isequal(size(old.logs.applied.values),size(r.logs.applied.values)),'ey_max_abs_difference',NaN, ...
        'command_max_abs_difference',NaN,'truth_max_abs_difference',NaN);
    if cmp.same_lengths
        cmp.ey_max_abs_difference=max(abs(old.logs.controller.values(:,1)-r.logs.controller.values(:,1)));
        cmp.command_max_abs_difference=max(abs(old.logs.applied.values(:)-r.logs.applied.values(:)));
    end
    if isequal(size(old.logs.truth.values),size(r.logs.truth.values))
        cmp.truth_max_abs_difference=max(abs(old.logs.truth.values(:)-r.logs.truth.values(:)));
    end
    cmp.passed=cmp.same_lengths && cmp.ey_max_abs_difference<=1e-9 && cmp.command_max_abs_difference<=1e-9;
    summary.regression=cmp; summary.passed=cmp.passed;
else
    summary.passed=summary.execution_status=="COMPLETED" && summary.analysis_status=="COMPLETED";
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function r=loadRun(unified,caseId)
q=load(fullfile(unified,sprintf('case_%03d',caseId),'run.mat'),'r','exception');
assert(isempty(q.exception) && ~isempty(q.r),'PFCS:Stage2:Record','Sealed record %d is unavailable.',caseId);
r=q.r;
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:Stage2:Overwrite','Refusing to overwrite %s.',file);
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

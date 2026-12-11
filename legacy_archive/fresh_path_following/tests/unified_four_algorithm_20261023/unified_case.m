function summary=unified_case(root,out,caseId)
%UNIFIED_CASE One reserved, non-retriable trajectory of the unified test.
% Arms: RL (frozen original Actor), A (Fixed-MPC), D (MHE-MPC with the
% opt-in linear_measured + path_station input semantics), FUSION and
% ZERO_WEIGHT (frozen fusion with the same two MHE options added in memory
% only). Calls and Plant binding follow tests/frozen_fusion_evidence; no
% production source, Actor, Critic, weight or default is changed. The Python
% launcher owns the per-process and global deadlines and never retries.
root=char(root); out=char(out); here=fileparts(mfilename('fullpath'));
addpath(root,fullfile(root,'src'),fullfile(root,'tests','frozen_fusion_evidence'),here);
assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')), ...
    'PFCS:Unified:Shadow','Production MHE must resolve from src.');
manifest=jsondecode(fileread(fullfile(out,'manifest.json')));
entry=manifest(caseId); assert(entry.case_id==caseId,'PFCS:Unified:Manifest','Manifest order differs.');
caseDir=fullfile(out,sprintf('case_%03d',caseId)); if ~isfolder(caseDir), mkdir(caseDir); end
startedFile=fullfile(caseDir,'matlab_started.json');
assert(~isfile(startedFile),'PFCS:Unified:RepeatedAttempt','This case already started; retries are forbidden.');
writeJson(startedFile,struct('case_id',caseId,'started_utc',utcNow(),'retry_allowed',false));
arm=string(entry.arm); k=entry.condition_index; n=entry.scene;
summary=struct('case_id',caseId,'arm',arm,'condition_index',k,'scene',n, ...
    'execution_status',"NOT_STARTED",'analysis_status',"NOT_STARTED",'wall_timeout',false, ...
    'conclusion_allowed',false);
r=[]; raw=[]; exception=[]; elapsed=NaN; mheCfg=[]; policy=[];
cleanup=onCleanup(@resetHarness);
try
    S=unified_scenes(root); d=S.scenes{n}; a=d.row;
    summary.condition=S.condition_names(k); summary.scenario_order=a.scenario_order;
    summary.path_id=string(a.path_id); summary.speed_mps=a.speed_mps;
    summary.requested_duration_s=a.requested_duration_s;
    variant=[]; loadId="empty"; override=struct('rhoCalpha',1.1);
    if k>1, variant=S.variants{k,n}; loadId="variant"; override=struct(); end
    initial=struct('s',2,'ey',.4,'ePsi',0); wallLimit=820;
    ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023", ...
        'candidate_id',"gentle_tracking",'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
    shadow=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC", ...
        'estimator_profile',"JOINT_PAPER",'arrival_penalty_mode',"joint",'stop_at_path_end',true, ...
        'input_reconstruction',"linear_measured",'curvature_reconstruction',"path_station", ...
        'published_state',"estimate");
    declaration=struct('entry',entry,'condition',S.condition_names(k),'scene_row',a, ...
        'path',d.path,'variant',variant,'load_id',loadId,'plant_override',override, ...
        'initial',initial,'wall_limit_s',wallLimit,'weights',S.weights,'conclusion_allowed',false);
    if arm=="D", declaration.mhe_options=shadow; end
    watch=tic;
    switch arm
        case "RL"
            [c0,~,~]=fusion_shared_rl_scenario_runner('configuration'); policy=c0.policy;
            rctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',wallLimit, ...
                'controller_interface',"ORIGINAL",'model_file',string(fullfile(caseDir,'model_rl.slx')), ...
                'study_purpose',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'training_exploration',false);
            save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
            r=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
                initial,a.requested_duration_s,policy,override,rctx,variant);
        case "A"
            save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
            fixed_mpc_scenario_runner('reset');
            r=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
                initial,override,a.requested_duration_s,ctx,[],variant);
        case "D"
            save(fullfile(caseDir,'predeclared.mat'),'declaration','-v7.3');
            fixed_mpc_scenario_runner('reset');
            r=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
                initial,override,a.requested_duration_s,ctx,shadow,variant);
        case {"FUSION","ZERO_WEIGHT"}
            name="FUSION"; if arm=="ZERO_WEIGHT", name="MPC_ONLY_ABLATION"; end
            [c,v,~]=fusion_shared_rl_scenario_runner('matrix_configuration',d,name,wallLimit);
            c.feedback_mode="FULL";
            c.mhe.inputReconstruction="linear_measured";
            c.mhe.curvatureReconstruction="path_station";
            if k>1
                [plant,np,forcing]=pfcs_mismatch_plant_bind(variant,a.requested_duration_s);
                nom=fusion_mpc_nominal_model(np);
                assert(max(abs(nom.modelGain-c.nom.modelGain))<1e-10,'PFCS:Unified:Nominal','Fusion nominal differs.');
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
            r=restored_shared_rl_baseline_analysis('bridge',raw,loadRl(out,entry.rl_case_id));
        otherwise
            error('PFCS:Unified:Arm','Unknown arm %s.',arm);
    end
    elapsed=toc(watch);
catch ME
    exception=exceptionRecord(ME);
end
save(fullfile(caseDir,'run.mat'),'r','raw','exception','elapsed','-v7.3');
summary.wall_seconds=elapsed;
if ~isempty(exception) || isempty(r) || isempty(r.logs.truth.t)
    summary.execution_status="FAILED"; summary.analysis_status="NO_TRAJECTORY";
    if ~isempty(exception), summary.exception=exception; end
    writeJson(fullfile(caseDir,'summary.json'),summary);
    fprintf('CASE_FINISH %s\n',jsonencode(summary)); return;
end
summary.wall_timeout=string(r.termination.logical_reason)=="WALL_CLOCK_TIMEOUT" || ...
    (isfield(r.meta,'wall_clock_timeout_observed') && logical(r.meta.wall_clock_timeout_observed));
summary.execution_status="COMPLETED"; if summary.wall_timeout, summary.execution_status="WALL_TIMEOUT"; end
try
    assert(logical(r.meta.truth_isolation_wiring_verified),'PFCS:Unified:TruthIsolation','Truth isolation failed.');
    if arm~="RL"
        rl=loadRl(out,entry.rl_case_id);
        summary.initial_truth_difference=max(abs(r.logs.truth.values(1,:)-rl.logs.truth.values(1,:)));
        summary.initial_sensor_difference=max(abs(r.logs.sensor.values(1,:)-rl.logs.sensor.values(1,:)));
        assert(summary.initial_truth_difference<1e-9 && summary.initial_sensor_difference<1e-9, ...
            'PFCS:Unified:InitialState','Initial Plant/Sensor state differs from the RL record.');
    end
    if ismember(arm,["RL","FUSION","ZERO_WEIGHT"])
        summary.actor_replay=restored_shared_rl_baseline_analysis('replay',r,policy,restored_shared_rl_baseline_protocol());
    end
    s=unified_analyze(r,d,arm,elapsed,k,caseDir,mheCfg);
    names=fieldnames(s);
    for j=1:numel(names), summary.(names{j})=s.(names{j}); end
    summary.analysis_status="COMPLETED";
catch ME
    summary.analysis_status="FAILED"; summary.analysis_exception=exceptionRecord(ME);
end
writeJson(fullfile(caseDir,'summary.json'),summary);
fprintf('CASE_FINISH %s\n',jsonencode(summary));
end

function rl=loadRl(out,rlCase)
q=load(fullfile(out,sprintf('case_%03d',rlCase),'run.mat'),'r','exception');
assert(isempty(q.exception) && ~isempty(q.r),'PFCS:Unified:RlRecord','RL record of this scene is unavailable.');
rl=q.r;
end

function value=exceptionRecord(e)
value=struct('identifier',string(e.identifier),'message',string(e.message), ...
    'report',string(getReport(e,'extended','hyperlinks','off')));
end

function writeJson(file,value)
assert(~isfile(file),'PFCS:Unified:Overwrite','Refusing to overwrite %s.',file);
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

classdef mismatchPlantIntegrationTest < matlab.unittest.TestCase
    properties (TestParameter)
        kind={'baseline','fixed','varying','disturbed'};
        owner={'Fixed-MPC','MHE-MPC','RL'};
    end
    methods (TestClassSetup)
        function paths(tc)
            root=fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function shortInterfaceAndBaselineRegression(tc,kind,owner)
            e=shortRun(kind,owner);
            tc.verifyTrue(e.completed);
            tc.verifyTrue(e.isolated);
            tc.verifyLessThanOrEqual(e.payload_error,1e-9);
            tc.verifyLessThanOrEqual(e.force_error,1e-9);
            tc.verifyLessThanOrEqual(e.baseline_command_error,1e-6);
            tc.verifyLessThanOrEqual(e.baseline_sensor_error,1e-6);
            tc.verifyTrue(e.nominal_parameters_preserved);
            tc.verifyTrue(e.frozen_rl_verified);
        end
    end
end

function evidence=shortRun(kind,owner)
root=fileparts(fileparts(mfilename('fullpath')));
source=fullfile(root,'results','mhe_joint_validation','tracking_matrix_20260912_183857_680');
z=load(fullfile(source,'report.mat'),'report'); b=z.report; d=b.declaration.scenarios{1}; a=d.row;
p=init_pfcs18_params(); p.plant.Calpha0=p.plant.Calpha0*a.rho_calpha;
nom=fixed_mpc_initial_parameter_snapshot(p);
dist=struct('time_s',[0,.5,1.5,2.5,3],'lateral_force_n',[0,0,100,0,0],'application_height_m',1);
switch kind
    case 'baseline',v=[]; loadId="empty"; override=struct('rhoCalpha',a.rho_calpha);
    case 'fixed',v=plant_fixed_parameter_mismatch(p,300);
    case 'varying',v=plant_time_varying_mismatch(p,[0,3],[300,301]);
    case 'disturbed',v=plant_time_varying_disturbed_mismatch(p,[0,3],[300,301],dist);
end
if ~isempty(v),loadId="variant";override=struct();end
initial=struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad);
ctx=struct('tuning_set_id',"MISMATCH_INTERFACE_ONLY",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',b.declaration.weights);
fprintf('INTERFACE_START %s %s duration=3s\n',kind,owner);
cleanup=onCleanup(@()fixed_mpc_scenario_runner('reset'));
switch owner
    case 'Fixed-MPC'
        run=fixed_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            initial,override,3,ctx,[],v);
        z=load(fullfile(source,'scenarios','case_1_1.mat'),'record'); previous=z.record.run;
    case 'MHE-MPC'
        run=mhe_mpc_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            initial,override,3,"M4",ctx,"JOINT_PAPER",v);
        z=load(fullfile(source,'scenarios','case_1_2.mat'),'record'); previous=z.record.run;
    case 'RL'
        z=load(fullfile(root,'results','rl_td3_preview_training','small_joint_20260914_212745_527','final_state.mat'),'state');
        policy=struct('schema_version',"PFCS_RL_TD3_PREVIEW_POLICY_V1",'cfg',z.state.cfg, ...
            'actor',z.state.actor,'UseExplorationPolicy',false);
        ctx=struct('plant_solver',"ode15s",'wall_clock_limit_s',120,'training_exploration',false);
        run=rl_td3_scenario_runner(d.path,a.speed_mps,loadId,a.sensor_profile_id,a.random_seed, ...
            initial,3,policy,override,ctx,v);
        z=load(fullfile(root,'results','rl_td3_preview_result_audit','current_mpc_tracking_20260915_164012_526','raw_rl_01.mat'),'run'); previous=z.run;
end
% Preserve the actual run even when a following assertion fails.
output=string(getenv('PFCS_MISMATCH_VALIDATION_OUTPUT'));
if strlength(output)>0,save(fullfile(output,string(kind)+"_"+string(owner)+".mat"),'run','v','-v7.3');end
assert(~isempty(run.logs.truth.t),'No trajectory returned.');
evidence=struct('completed',run.termination.logical_reason=="TIME_HORIZON_REACHED", ...
    'isolated',run.meta.truth_isolation_wiring_verified,'payload_error',0,'force_error',0, ...
    'baseline_command_error',0,'baseline_sensor_error',0, ...
    'nominal_parameters_preserved',true,'frozen_rl_verified',true);
if isempty(v)
    ticks=(0:.2:2.8).';
    command=interp1(run.logs.applied.t,run.logs.applied.values,ticks);
    oldCommand=interp1(previous.logs.applied.t,previous.logs.applied.values,ticks);
    evidence.baseline_command_error=max(abs(command-oldCommand),[],'all');
    sensors=interp1(run.logs.sensor.t,run.logs.sensor.values(:,2:8),ticks);
    oldSensors=interp1(previous.logs.sensor.t,previous.logs.sensor.values(:,2:8),ticks);
    evidence.baseline_sensor_error=max(abs(sensors-oldSensors),[],'all');
else
    expected=pfcs_mass_properties(v.plant.massModel,run.logs.truth.t);
    evidence.payload_error=max(abs(run.logs.truth.values(:,43)-expected.mg(:)));
    env=run.logs.environment;
    expectedForce=zeros(size(env.t));
    if strcmp(kind,'disturbed')
        expectedForce=interp1(dist.time_s,dist.lateral_force_n,env.t,'linear');
    end
    evidence.force_error=max(abs(env.values(:,3)-expectedForce));
    assert(max(abs(env.values(:,[2,4,5])),[],'all')==0);
    assert(isequal(run.meta.plant_variant.payload_kg,v.payload_kg));
    if ~strcmp(owner,'RL')
        cs=run.meta.controller_summary;
        evidence.nominal_parameters_preserved=cs.frozen_before_plant_override && ...
            ~cs.initial_parameters_copied_from_plant_t0 && ...
            norm(cs.theta0-nom.modelGain,inf)<1e-12 && ...
            cs.initial_parameter_snapshot_sha256==previous.meta.controller_summary.initial_parameter_snapshot_sha256;
        models=find_system('SearchDepth',0,'Type','block_diagram');
        models=models(startsWith(string(models),'PFCS_FMPSR_')); assert(numel(models)==1);
        mw=get_param(models{1},'ModelWorkspace');
        name='fmpsr_nom'; if strcmp(owner,'MHE-MPC'),name='fmpsr_anmpc_nom';end
        live=evalin(mw,name);
        assert(live.m==7800 && live.m~=expected.m(1));
    end
end
if strcmp(owner,'RL')
    c=run.logs.controller.values; trace=run.logs.policy_trace.values; active=c(:,11)>.5 & c(:,5)>.5;
    prediction=double(extractdata(predict(policy.actor,dlarray(single(trace(active,1:12).'),'CB'))));
    evidence.frozen_rl_verified=~run.meta.training_exploration && ...
        max(abs(prediction(:)-trace(active,13)))<5e-6;
end
cs=run.meta.controller_summary;
evidence.isolated=evidence.isolated && ~cs.runtime_truth_reads_allowed && ~cs.runtime_plant_parameter_reads_allowed;
if strlength(output)>0,save(fullfile(output,string(kind)+"_"+string(owner)+"_checks.mat"),'evidence');end
disp(jsonencode(evidence));
end

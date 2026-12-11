classdef mheJointIntegrationTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function paths(tc)
            root=fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function equalInitialSnapshotAndDirectUse(tc)
            p=init_pfcs18_params(); p.plant.Calpha0=p.plant.Calpha0*.9;
            [nom,~]=anmpc_nominal_model(p); fixed=fixed_mpc_initial_parameter_snapshot(p);
            cfg=mhe_joint_config(nom,anmpc_config(),sensor_config("SENS-IDEAL-SYNC"));
            e=zeros(15,1); e(1)=4101; e(2)=1; e(7:10)=cfg.theta0*.9;
            [theta,~,has,info]=anmpc_parameter_input(e,cfg,cfg.theta0,false,nom.modelGain);
            tc.verifyEqual(cfg.theta0,fixed.modelGain,AbsTol=1e-12);
            tc.verifyEqual(theta,e(7:10),AbsTol=1e-12);
            tc.verifyTrue(has); tc.verifyEqual(info.source,"CURRENT_MHE");
        end
        function unavailableEstimateHoldsLatest(tc)
            nom=anmpc_nominal_model(init_pfcs18_params());
            cfg=mhe_joint_config(nom,anmpc_config(),sensor_config("SENS-IDEAL-SYNC"));
            e=zeros(15,1); e(1)=4101; e(7:10)=NaN;
            prior=cfg.theta0*.95;
            [theta,~,has]=anmpc_parameter_input(e,cfg,prior,true,nom.modelGain);
            tc.verifyEqual(theta,prior,AbsTol=1e-12); tc.verifyTrue(has);
        end
        function shortClosedLoopAndCausalReplay(tc)
            evidence=shortRun();
            tc.verifyTrue(evidence.completed);
            tc.verifyTrue(evidence.isolated);
            tc.verifyGreaterThan(evidence.usable,5);
            tc.verifyEqual(evidence.replayDifference,0,AbsTol=1e-9);
            tc.verifyEqual(evidence.absorbed,evidence.expectedAbsorbed);
            tc.verifyTrue(evidence.repeatRejected);
            tc.verifyTrue(evidence.futureRejected);
            tc.verifyEqual(evidence.initialDifference,0,AbsTol=1e-12);
        end
    end
end

function evidence=shortRun()
root=fileparts(fileparts(mfilename('fullpath')));
z=load(fullfile(root,'results','fixed_mpc_path_speed_matrix', ...
    'gentle_20260911_144754_812','report.mat'),'report');
d=z.report.declaration.scenarios{1}; a=d.row;
ctx=struct('tuning_set_id',"JOINT_MHE_EXPLORATORY",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',z.report.declaration.weights);
cleanup=onCleanup(@()fixed_mpc_scenario_runner("reset"));
run=mhe_mpc_scenario_runner(d.path,a.speed_mps,a.load_id,a.sensor_profile_id, ...
    a.random_seed,struct('ey',a.initial_ey_m,'ePsi',a.initial_epsi_rad), ...
    struct('rhoCalpha',a.rho_calpha),3,"M4",ctx,"JOINT_PAPER");
assert(~isempty(run.logs.truth.t),jsonencode(run));
cfg=run.meta.mhe_joint_config; sc=sensor_config(a.sensor_profile_id);
m=mhe_joint_runtime("init",cfg); difference=0;
for i=1:numel(run.logs.mhe.estimate.t)
    t=run.logs.mhe.estimate.t(i);
    [m,e,~]=mhe_joint_runtime("step",cfg,m,t,run.logs.sensor.values(i,:)', ...
        run.logs.mhe.arrivals.values(i,:)',d.path,run.refCfg,sc);
    difference=max(difference,max(abs(e-run.logs.mhe.estimate.values(i,:)')));
end
repeatRejected=false; futureRejected=false;
try
    mhe_joint_runtime("step",cfg,m,t,run.logs.sensor.values(end,:)', ...
        run.logs.mhe.arrivals.values(end,:)',d.path,run.refCfg,sc);
catch ex
    repeatRejected=strcmp(ex.identifier,'PFCS:JointMHE:RepeatedTick');
end
try
    first=mhe_joint_runtime("init",cfg);
    mhe_joint_runtime("step",cfg,first,0,run.logs.sensor.values(1,:)', ...
        run.logs.mhe.arrivals.values(end,:)',d.path,run.refCfg,sc);
catch ex
    futureRejected=strcmp(ex.identifier,'PFCS:JointMHE:FutureData');
end
evidence=struct('completed',run.termination.logical_reason=="TIME_HORIZON_REACHED", ...
    'isolated',run.meta.truth_isolation_wiring_verified, ...
    'usable',sum(run.logs.mhe.estimate.values(:,2)), ...
    'replayDifference',difference,'absorbed',m.prior.measurementsAbsorbed, ...
    'expectedAbsorbed',max(0,numel(run.logs.mhe.estimate.t)-cfg.Ne-1), ...
    'repeatRejected',repeatRejected,'futureRejected',futureRejected, ...
    'initialDifference',norm(cfg.theta0-run.meta.controller_summary.theta0,inf));
% Persist narrow evidence in the caller-owned validation run, when provided.
output=getenv('PFCS_JOINT_VALIDATION_OUTPUT');
if strlength(string(output))>0
    save(fullfile(output,'short_closed_loop.mat'),'run','evidence','-v7.3');
end
disp(jsonencode(evidence));
end

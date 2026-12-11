function report=test_time_varying_load(root,out)
%TEST_TIME_VARYING_LOAD Configuration checks only; no optimizer or vehicle run.
root=char(root);out=char(out);dest=fullfile(out,'preflight');
if ~isfolder(dest),mkdir(dest);end
assert(~isfile(fullfile(dest,'summary.json')),'Preflight cannot be repeated.');
addpath(root,fullfile(root,'src'));
report=struct('passed',false,'optimization_calls',0,'vehicle_trajectories',0, ...
    'checks',strings(0,1),'failure',"");
try
    assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')));
    p=init_pfcs18_params();
    v=plant_time_varying_mismatch(p,[0;5;25],[100;100;300]);
    [plant,nominal,forcing,rebuilt]=pfcs_mismatch_plant_bind(v,64);
    assert(isequaln(v,rebuilt) && v.kind=="time_varying_mismatch");
    assert(~v.conclusion_allowed && all(forcing.lateral_force_data(:,2)==0));
    mark('immutable_time_varying_variant_and_zero_external_force');
    tq=[0 2.5 5 10 15 20 25 30 64];
    props=pfcs_mass_properties(plant.massModel,tq);
    expected=[100 100 100 150 200 250 300 300 300];
    close(props.mg,expected,1e-10);
    close(props.m,plant.massModel.chassisMass+expected,1e-10);
    close(props.lf+props.lr,plant.massModel.L*ones(size(tq)),1e-12);
    assert(all(isfinite(props.Iz)) && all(props.Iz>0));
    assert(props.lr(end)~=props.lr(1) && props.Iz(end)~=props.Iz(1));
    mark('ramp_endpoint_hold_and_consistent_mass_geometry_inertia');
    [base,baseAudit]=fixed_mpc_initial_parameter_snapshot(p);
    [fixed,fixedAudit]=fixed_mpc_initial_parameter_snapshot(nominal);
    [adaptive,adaptiveAudit]=anmpc_nominal_model(nominal);
    assert(isequal(baseAudit.parameter_snapshot,fixedAudit.parameter_snapshot));
    assert(isequal(fixedAudit.parameter_snapshot,adaptiveAudit.parameter_snapshot));
    close(base.modelGain,adaptive.modelGain,1e-12);
    assert(plant.m==fixed.m+100 && nominal.plant.massModel.payload==0);
    mark('controller_empty_nominal_snapshot_isolated_from_actual_load');
    cfg=mhe_joint_config(adaptive,anmpc_config(),sensor_config('SENS-IDEAL-SYNC'));
    assert(cfg.Tsync==.2 && cfg.arrivalPenaltyMode=="joint" && ...
        isempty(cfg.runtime.parameterRateLimitPerS));
    assert(isequal(cfg.runtime.parameterLower,-ones(4,1)) && ...
        isequal(cfg.runtime.parameterUpper,.8*ones(4,1)));
    box=[-.5 .8;-.3 .8;-.8 .8;-.1 .8];
    candidate=mhe_joint_apply_parameter_bounds(cfg,box);
    candidate.arrivalPenaltyMode="state_marginal";
    restored=candidate;restored.arrivalPenaltyMode=cfg.arrivalPenaltyMode;
    restored.runtime.parameterLower=cfg.runtime.parameterLower;
    restored.runtime.parameterUpper=cfg.runtime.parameterUpper;
    assert(isequaln(restored,cfg));
    [lo,hi]=mhe_joint_parameter_bounds(candidate,NaN,NaN);
    assert(isequal([lo hi],box) && isempty(candidate.runtime.parameterRateLimitPerS));
    mark('only_direct_parameter_arrival_mode_and_fixed_box_differ_rate_off');
    path=reference_path_library("s_bend",struct('radius',5.2,'arcAngle',pi/2, ...
        'leadIn',20,'insert',10,'leadOut',20));
    assert(abs(path.totalLength-(50+5.2*pi))<1e-10);
    assert((path.totalLength-2)/2>25 && 64>25);
    mark('declared_path_and_horizon_cover_complete_load_ramp');
    report.passed=true;
catch ME
    report.failure=string(ME.identifier)+": "+string(ME.message);report.stack=ME.stack;
end
fid=fopen(fullfile(dest,'summary.json'),'w');assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));fclose(fid);
assert(report.passed,'PFCS:TimeVaryingLoad:Preflight','%s',report.failure);
    function mark(name),report.checks(end+1,1)=string(name);end
end
function close(a,b,tolerance)
assert(isequal(size(a),size(b)) && max(abs(a(:)-b(:)))<tolerance,'Numerical check failed.');
end

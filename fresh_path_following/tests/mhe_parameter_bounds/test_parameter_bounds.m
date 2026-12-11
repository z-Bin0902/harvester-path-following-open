function report=test_parameter_bounds(root,out)
%TEST_PARAMETER_BOUNDS Non-optimizing checks for one fixed parameter box.
root=char(root);out=char(out);dest=fullfile(out,'preflight');
if ~isfolder(dest),mkdir(dest);end
assert(~isfile(fullfile(dest,'summary.json')),'Preflight cannot be repeated.');
addpath(root,fullfile(root,'src'));
report=struct('passed',false,'optimization_calls',0,'vehicle_trajectories',0, ...
    'checks',strings(0,1),'failure',"");
try
    assert(strcmp(which('mhe_joint_solve'),fullfile(root,'src','mhe_joint_solve.m')));
    p=init_pfcs18_params();nom=anmpc_nominal_model(p);
    cfg=mhe_joint_config(nom,anmpc_config(),sensor_config('SENS-IDEAL-SYNC'));
    box=[-.5 .8;-.3 .8;-.8 .8;-.1 .8];
    assert(cfg.Tsync==.2 && cfg.arrivalPenaltyMode=="joint" && ...
        isempty(cfg.runtime.parameterRateLimitPerS));
    assert(isequal(cfg.runtime.parameterLower,-ones(4,1)) && ...
        isequal(cfg.runtime.parameterUpper,.8*ones(4,1)));
    assert(isequaln(mhe_joint_apply_parameter_bounds(cfg,[]),cfg));
    mark('default_wide_joint_and_empty_override_unchanged');
    narrow=mhe_joint_apply_parameter_bounds(cfg,box);
    assert(isequal(narrow.runtime.parameterLower,box(:,1)) && ...
        isequal(narrow.runtime.parameterUpper,box(:,2)));
    restored=narrow;restored.runtime.parameterLower=cfg.runtime.parameterLower;
    restored.runtime.parameterUpper=cfg.runtime.parameterUpper;
    assert(isequaln(restored,cfg));
    mark('only_four_parameter_bounds_change');
    [lo,hi]=mhe_joint_parameter_bounds(narrow,NaN,NaN);
    assert(isequal([lo hi],box) && isempty(narrow.runtime.parameterRateLimitPerS));
    mark('rate_disabled_returns_entire_fixed_box');
    for bad={zeros(3,2),ones(4,2)*NaN,ones(4,2)*Inf,ones(4,2)*1i, ...
            [ones(4,1)*.1 ones(4,1)*.8],[-ones(4,1) -ones(4,1)*.1], ...
            [-ones(4,1)*1.1 ones(4,1)*.8],[-ones(4,1) ones(4,1)*.9], ...
            zeros(4,2),cell(0)}
        rejects(@()mhe_joint_apply_parameter_bounds(cfg,bad{1}));
    end
    mark('malformed_expanding_reversed_and_nominal_excluding_boxes_rejected');
    % At the same decision vector all cost, derivatives, dynamic trajectory,
    % and state constraints must be identical under either parameter box.
    for mode=["joint","state_marginal"]
        wide=cfg;wide.arrivalPenaltyMode=mode;
        bounded=mhe_joint_apply_parameter_bounds(wide,box);
        assert(~isfield(wide,'arrivalConstraint'));
        prior=mhe_joint_arrival('init',wide);Y=zeros(4,2);U=[.02;2;0];
        z=[.1;.01;.02;.01;-.1;.2;.1;.3;0;0];
        problem=struct('Y',Y,'U',U,'prior',prior,'cfg',wide);
        a=mhe_joint_solve('evaluate',problem,z,[],[]);
        problem.cfg=bounded;b=mhe_joint_solve('evaluate',problem,z,[],[]);
        assert(isequaln(a,b));
        assert(isequaln(mhe_joint_arrival('shift',wide,prior,Y(:,1),U), ...
            mhe_joint_arrival('shift',bounded,prior,Y(:,1),U)));
    end
    mark('both_arrival_modes_objective_gradient_trajectory_prior_unchanged');
    schema=mhe_joint_output_schema();e=zeros(schema.estimateWidth,1);
    e(schema.estimate.schemaCode)=schema.schema_code;e(schema.estimate.valid)=1;
    for rho=[zeros(4,1),box(:,1),box(:,2)]
        theta=narrow.theta0+abs(narrow.theta0).*rho;
        e(schema.estimate.theta)=theta;
        [applied,next,has]=anmpc_parameter_input(e,narrow,narrow.theta0,false,narrow.theta0);
        close(applied,theta);close(next,theta);assert(has);
    end
    mark('nominal_and_each_box_endpoint_accepted_by_mpc');
    for i=1:4
        rho=zeros(4,1);rho(i)=box(i,1)-.01;
        e(schema.estimate.theta)=cfg.theta0+abs(cfg.theta0).*rho;
        [wideApplied,~,wideHas]=anmpc_parameter_input(e,cfg,cfg.theta0,false,cfg.theta0);
        close(wideApplied,e(schema.estimate.theta));assert(wideHas);
        [narrowApplied,~,narrowHas]=anmpc_parameter_input(e,narrow,cfg.theta0,false,cfg.theta0);
        close(narrowApplied,cfg.theta0);assert(~narrowHas);
    end
    mark('old_range_points_outside_new_lower_bounds_rejected');
    previous=cfg.theta0+abs(cfg.theta0).*(box(:,1)/2);
    e(schema.estimate.valid)=0;
    [held,next,has]=anmpc_parameter_input(e,narrow,previous,true,cfg.theta0);
    close(held,previous);close(next,previous);assert(has);
    mark('unusable_estimate_keeps_previous_feasible_parameters');
    report.passed=true;
catch ME
    report.failure=string(ME.identifier)+": "+string(ME.message);report.stack=ME.stack;
end
fid=fopen(fullfile(dest,'summary.json'),'w');assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));fclose(fid);
assert(report.passed,'PFCS:ParameterBounds:Preflight','%s',report.failure);
    function mark(name),report.checks(end+1,1)=string(name);end
end
function close(a,b)
assert(isequal(size(a),size(b)) && max(abs(a(:)-b(:)))<1e-12,'Numerical check failed.');
end
function rejects(f)
caught=false;
try,f();catch ME,caught=strcmp(ME.identifier,'PFCS:JointMHE:ParameterBounds');end
assert(caught,'Invalid bounds were not rejected by the declared validation.');
end

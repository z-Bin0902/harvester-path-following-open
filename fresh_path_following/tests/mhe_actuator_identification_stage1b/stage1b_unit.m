function summary=stage1b_unit(root,out)
%STAGE1B_UNIT T3 of docs/MHE_ACTUATOR_STAGE1B_PROTOCOL.md (zero Plant).
% Re-runs the stage-1 unit tests with the new default excitation gate, then
% checks that invalid mpc_actuator_parameters options are rejected by the
% runner before any harness build or Plant simulation.
root=char(root); out=char(out);
base=stage1_unit_tests(root,out);
res=containers.Map(); for i=1:numel(base.results), res(char(base.results{i}.id))=base.results{i}; end
u4=res('U4').detail;
validation=optionValidation(root);
gate=struct('U1',res('U1').passed,'U2',res('U2').passed,'U3',res('U3').passed, ...
    'U4_jacobian',isfield(u4,'jacobian') && u4.jacobian.passed, ...
    'U4_damping',isfield(u4,'damping') && u4.damping.passed, ...
    'U4_feasibility',isfield(u4,'feasibility') && u4.feasibility.passed, ...
    'option_validation',validation.passed);
summary=struct('gate',gate,'gate_passed',all(cell2mat(struct2cell(gate))), ...
    'U4_prediction_stage1_criterion_report_only',fieldOr(u4,'prediction'), ...
    'option_validation',validation,'vehicle_trajectories',0,'conclusion_allowed',false);
fid=fopen(fullfile(out,'unit_summary_1b.json'),'w'); assert(fid>=0);
fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true)); fclose(fid);
fprintf('UNIT1B gate_passed=%d\n',summary.gate_passed);
end

function v=fieldOr(s,name)
if isfield(s,name), v=s.(name); else, v=struct(); end
end

function o=optionValidation(root)
addpath(fullfile(root,'tests','unified_four_algorithm_20261023'));
S=unified_scenes(root); d=S.scenes{6}; a=d.row;
ctx=struct('tuning_set_id',"UNIFIED_FOUR_ALGORITHM_TEST_20261023",'candidate_id',"gentle_tracking", ...
    'phase',"NOMINAL_CANDIDATE",'weights',S.weights);
D=struct('enabled',true,'mode',"M4",'controller_authority',"MHE_MPC",'estimator_profile',"JOINT_PAPER", ...
    'arrival_penalty_mode',"joint",'stop_at_path_end',true,'input_reconstruction',"linear_measured", ...
    'curvature_reconstruction',"path_station",'published_state',"estimate");
good=struct('wn',2.2,'zeta',.56,'offset_deg',0);
cases={};
s=D; s.mpc_actuator_parameters=good;                                  cases(end+1,:)={"no_second_order",s,'PFCS:FixedMpcRunner:ActuatorParameters'};
s=D; s.mpc_actuator_model="first"; s.mpc_actuator_parameters=good;    cases(end+1,:)={"first_order",s,'PFCS:FixedMpcRunner:ActuatorParameters'};
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=rmfield(good,'zeta'); cases(end+1,:)={"missing_field",s,'PFCS:FixedMpcRunner:ActuatorParameters'};
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=setfield(good,'wn',5); cases(end+1,:)={"wn_out_of_bounds",s,'PFCS:FixedMpcRunner:ActuatorParameters'}; %#ok<SFLD>
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=setfield(good,'offset_deg',4); cases(end+1,:)={"offset_out_of_bounds",s,'PFCS:FixedMpcRunner:ActuatorParameters'}; %#ok<SFLD>
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=setfield(good,'zeta',NaN); cases(end+1,:)={"non_finite",s,'PFCS:FixedMpcRunner:ActuatorParameters'}; %#ok<SFLD>
s=struct('enabled',false,'mode',"M0",'mpc_actuator_parameters',good); cases(end+1,:)={"fixed_scope",s,'PFCS:FixedMpcRunner:ActuatorScope'};
% Control: a valid option passes parsing and stops at the invalid Plant override below.
s=D; s.mpc_actuator_model="second"; s.mpc_actuator_parameters=good;  cases(end+1,:)={"valid_accepted",s,'PFCS:FixedMpcRunner:PositiveScalar'};
% The invalid Plant override (rhoCalpha=-1) is checked right after option parsing
% and before any harness build, so no case can reach a simulation.
o.cases={}; o.passed=true;
for i=1:size(cases,1)
    id="";
    try
        fixed_mpc_scenario_runner(d.path,a.speed_mps,"empty",a.sensor_profile_id,a.random_seed, ...
            struct('s',2,'ey',.4,'ePsi',0),struct('rhoCalpha',-1),a.requested_duration_s,ctx,cases{i,2},[]);
        id="NO_ERROR";
    catch ME
        id=string(ME.identifier);
    end
    ok=id==string(cases{i,3});
    o.cases{end+1}=struct('name',cases{i,1},'expected',string(cases{i,3}),'observed',id,'passed',ok);
    o.passed=o.passed && ok;
end
fixed_mpc_scenario_runner("reset");
end

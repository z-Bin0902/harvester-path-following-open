function variant=pfcs_mismatch_plant(kind,nominalPFCS,timeS,payloadKg,disturbance)
%PFCS_MISMATCH_PLANT Validated configurations of the unchanged 18-state Plant.
% No experiment amplitudes are defaulted. This factory never simulates,
% reads files, chooses a controller, or modifies its supplied nominal data.
kind=string(kind);
kinds=["fixed_parameter_mismatch","time_varying_mismatch","time_varying_disturbed_mismatch","constant_load_force_test"];
assert(isscalar(kind) && any(kind==kinds),'PFCS:MismatchPlant:Kind','Unknown Plant kind.');
assert(isstruct(nominalPFCS) && isscalar(nominalPFCS) && isfield(nominalPFCS,'plant') && ...
    isfield(nominalPFCS,'mass_model'),'PFCS:MismatchPlant:Nominal','Explicit nominal PFCS configuration required.');
timeS=column(timeS); payloadKg=column(payloadKg);
assert(numel(timeS)==numel(payloadKg) && timeS(1)==0 && all(diff(timeS)>0), ...
    'PFCS:MismatchPlant:Schedule','Schedule starts at zero with strictly increasing times.');
configuredMax=max(nominalPFCS.mass_model.payload(:));
assert(all(payloadKg>=0 & payloadKg<=configuredMax),'PFCS:MismatchPlant:PayloadRange', ...
    'Payload must stay within the supplied configuration payload range.');
nominal=nominalPFCS; props=pfcs_mass_properties(nominal.plant.massModel,0);
forceTest=kind=="constant_load_force_test";
if ~forceTest
    assert(abs(payloadKg(1)-props.mg)>1e-9,'PFCS:MismatchPlant:NoInitialMismatch', ...
        'Mismatch Plant requires an initial payload different from the nominal value.');
end
nominal.plant.massModel.time=0; nominal.plant.massModel.payload=props.mg;
nominal.plant.m=props.m; nominal.plant.lf=props.lf; nominal.plant.lr=props.lr;
nominal.plant.hG=props.hG; nominal.plant.Iz=props.Iz;
if kind==kinds(1) || forceTest
    assert(numel(timeS)==1,'PFCS:MismatchPlant:Constant','Fixed mismatch requires a scalar payload.');
else
    assert(numel(timeS)>=2 && any(diff(payloadKg)~=0),'PFCS:MismatchPlant:TimeVarying', ...
        'Time-varying mismatch requires a nonconstant payload schedule.');
end
if kind==kinds(3) || forceTest
    expected={'time_s';'lateral_force_n';'application_height_m'};
    assert(isstruct(disturbance) && isscalar(disturbance) && ...
        isequal(sort(fieldnames(disturbance)),sort(expected)), ...
        'PFCS:MismatchPlant:Disturbance','Explicit lateral force times, values, and height required.');
    dt=column(disturbance.time_s); fy=column(disturbance.lateral_force_n);
    h=disturbance.application_height_m;
    assert(numel(dt)==numel(fy) && numel(dt)>=3 && dt(1)==0 && all(diff(dt)>0) && ...
        fy(1)==0 && fy(end)==0 && (forceTest || any(fy~=0)),'PFCS:MismatchPlant:Disturbance', ...
        'Force must begin/end at zero. Only constant-load tests allow an all-zero comparison.');
    assert(isnumeric(h) && isreal(h) && isscalar(h) && isfinite(h) && h>=0, ...
        'PFCS:MismatchPlant:Height','Application height must be finite and nonnegative.');
    disturbance=struct('time_s',dt,'lateral_force_n',fy,'application_height_m',double(h));
else
    assert(isempty(disturbance),'PFCS:MismatchPlant:UnexpectedDisturbance','This Plant has no external force.');
    disturbance=struct('time_s',0,'lateral_force_n',0,'application_height_m',0);
end
plant=nominal.plant;
plant.massModel.time=timeS; plant.massModel.payload=payloadKg;
actual=pfcs_mass_properties(plant.massModel,0);
plant.m=actual.m; plant.lf=actual.lf; plant.lr=actual.lr; plant.hG=actual.hG; plant.Iz=actual.Iz;
names=["固定参数失配 Plant","时变参数失配 Plant","时变失配与扰动 Plant","固定载荷侧向力对照 Plant"];
variant=struct('schema_version',"PFCS_MISMATCH_PLANT_V1",'kind',kind, ...
    'display_name',names(kind==kinds),'plant_function',"plant_known_18state_sfun", ...
    'nominal_pfcs',nominal,'plant',plant,'time_s',timeS,'payload_kg',payloadKg, ...
    'disturbance',disturbance,'configured_payload_max_kg',configuredMax, ...
    'result_category',kind,'initial_nominal_payload_kg',props.mg, ...
    'controller_parameter_source',"FIXED_NOMINAL_CONFIGURATION_NOT_SCENARIO_TRUTH", ...
    'parameter_interpolation',"LINEAR_ENDPOINT_HOLD_QUASISTATIC", ...
    'force_frame',"BODY",'conclusion_allowed',false);
end

function value=column(value)
assert(isnumeric(value) && isreal(value) && isvector(value) && ~isempty(value) && ...
    all(isfinite(value(:))),'PFCS:MismatchPlant:Numeric','Finite numeric vector required.');
value=double(value(:));
end

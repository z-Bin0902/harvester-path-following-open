function [plant,nominalPFCS,forcing,variant]=pfcs_mismatch_plant_bind(variant,tEnd)
%PFCS_MISMATCH_PLANT_BIND Revalidate a variant and provide Plant-only forcing.
assert(isstruct(variant) && isscalar(variant) && isfield(variant,'schema_version') && ...
    variant.schema_version=="PFCS_MISMATCH_PLANT_V1",'PFCS:MismatchPlant:Schema','A mismatch Plant object is required.');
d=variant.disturbance;
if ~ismember(variant.kind,["time_varying_disturbed_mismatch","constant_load_force_test"]),d=[];end
rebuilt=pfcs_mismatch_plant(variant.kind,variant.nominal_pfcs,variant.time_s,variant.payload_kg,d);
assert(isequaln(variant,rebuilt),'PFCS:MismatchPlant:Modified','Reconstruct edited variants through their public constructor.');
validateattributes(tEnd,{'numeric'},{'real','scalar','finite','positive'});
assert(tEnd>=variant.time_s(end) && tEnd>=variant.disturbance.time_s(end), ...
    'PFCS:MismatchPlant:Horizon','Run horizon must cover all declared parameter and force events.');
plant=variant.plant; nominalPFCS=variant.nominal_pfcs;
d=variant.disturbance;
if numel(d.time_s)==1
    forceData=[0,0;tEnd,0];
else
    forceData=[d.time_s,d.lateral_force_n];
end
forcing=struct('lateral_force_data',forceData,'height_m',d.application_height_m);
end
